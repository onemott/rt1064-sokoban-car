#include <stdio.h>

#include "../CODE/classic_route_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

ClassicRouteHorizonRank rank(bool feasible,
                             int exact_distance,
                             int suffix_estimate,
                             int mixed_score,
                             int box_order,
                             int target_order,
                             int vehicle_turns = 0,
                             int box_route_penalty = 0,
                             int incoherent_push_cells = 0) {
    ClassicRouteHorizonRank value = {};
    value.feasible = feasible;
    value.incoherent_push_cells = incoherent_push_cells;
    value.exact_distance = exact_distance;
    value.suffix_estimate = suffix_estimate;
    value.vehicle_turns = vehicle_turns;
    value.box_route_penalty = box_route_penalty;
    value.mixed_score = mixed_score;
    value.stable_box_order = box_order;
    value.stable_target_order = target_order;
    return value;
}

ClassicProgressPrefixRank progress_prefix_rank(bool feasible,
                                                int prefix_distance,
                                                int tail_distance,
                                                int mixed_score,
                                                int box_order,
                                                int target_order,
                                                int vehicle_turns = 0,
                                                int box_route_penalty = 0) {
    ClassicProgressPrefixRank value = {};
    value.feasible = feasible;
    value.prefix_distance = prefix_distance;
    value.tail_distance = tail_distance;
    value.vehicle_turns = vehicle_turns;
    value.box_route_penalty = box_route_penalty;
    value.mixed_score = mixed_score;
    value.stable_box_order = box_order;
    value.stable_target_order = target_order;
    return value;
}

void test_total_vehicle_distance_beats_shorter_first_action() {
    const ClassicRouteHorizonRank short_now_long_tail =
        rank(true, 7, 30, 2, 0, 0);
    const ClassicRouteHorizonRank longer_now_short_tail =
        rank(true, 10, 18, 5, 1, 1);

    expect(classic_route_horizon_rank_better(longer_now_short_tail,
                                             short_now_long_tail,
                                             999999),
           "bounded route ranking minimizes complete vehicle distance");
    expect(!classic_route_horizon_rank_better(short_now_long_tail,
                                              longer_now_short_tail,
                                              999999),
           "a shorter first action cannot displace a shorter complete route");
}

void test_box_route_step_penalty_is_geometry_driven() {
    const int away = 9;
    const int cross = 64;
    const int turn = 3;
    const int reverse = 16;

    expect(classic_box_route_step_penalty(
               4, 4, 4, 5, 4, 7, -1, 3,
               away, cross, turn, reverse) == 0,
           "target-reducing straight pushes have no shape penalty");
    expect(classic_box_route_step_penalty(
               4, 4, 3, 4, 4, 7, 3, 0,
               away, cross, turn, reverse) == away + cross + turn,
           "leaving the target row accumulates the general detour costs");
    expect(classic_box_route_step_penalty(
               4, 6, 4, 7, 4, 6, 2, 3,
               away, cross, turn, reverse) == away + cross + turn + reverse,
           "immediate reversal combines away, crossing, turn, and reverse costs");
    expect(classic_box_route_step_penalty(
               4, 5, 4, 7, 4, 6, -1, 3,
               away, cross, turn, reverse) == cross,
           "crossing a target coordinate is detected without fixture data");
}

void test_box_route_coherence_is_geometry_driven() {
    expect(classic_box_route_step_is_coherent(
               6, 8, 8, 8, 8, 10),
           "a target-reducing push segment is coherent");
    expect(classic_box_route_step_is_coherent(
               8, 8, 8, 10, 8, 10),
           "a monotone L route may turn before completing");
    expect(!classic_box_route_step_is_coherent(
               6, 8, 6, 4, 8, 8),
           "a push segment that increases final-target distance is rejected");
    expect(!classic_box_route_step_is_coherent(
               8, 7, 8, 9, 8, 8),
           "crossing the final target coordinate is rejected");
}

void test_static_push_distance_respects_box_support_geometry() {
    const int rows = 7;
    const int cols = 7;
    const int infinity = 999999;
    unsigned char walls[rows * cols] = {};
    for (int r = 0; r < rows; ++r) {
        walls[r * cols] = 1;
        walls[r * cols + cols - 1] = 1;
    }
    for (int c = 0; c < cols; ++c) {
        walls[c] = 1;
        walls[(rows - 1) * cols + c] = 1;
    }
    walls[1 * cols + 2] = 1;

    int distances[rows * cols];
    int queue_cells[rows * cols];
    expect(classic_build_static_push_distances(
               walls, rows, cols, 4, 2, infinity,
               distances, queue_cells, rows * cols),
           "reverse push-distance construction succeeds on a bounded grid");
    expect(distances[2 * cols + 2] == 4,
           "a blocked support cell forces the box around a general detour");
    expect(distances[3 * cols + 2] == 1,
           "an unobstructed predecessor remains one push from the target");

    expect(classic_relaxed_assignment_is_usable(5, 7, 7, 2),
           "a complete relaxed assignment repairs an incomplete live graph");
    expect(!classic_relaxed_assignment_is_usable(7, 7, 7, 2),
           "a complete live assignment keeps the existing exact route costs");
    expect(!classic_relaxed_assignment_is_usable(5, 7, 6, 2),
           "an incomplete relaxed assignment cannot reserve targets");
    expect(!classic_relaxed_assignment_is_usable(5, 7, 7, 0),
           "the relaxed assignment must expose a currently executable edge");
}

void test_general_pairing_separates_box_work_from_vehicle_approach() {
    const ClassicPairingRank fewer_turns = {0, 8, 40, 2, 70, 90, 4, 2};
    const ClassicPairingRank more_turns = {0, 3, 18, 4, 30, 42, 1, 3};
    expect(classic_pairing_rank_better(more_turns, fewer_turns),
           "a shorter current-player route beats fewer turns");

    const ClassicPairingRank equal_turns_near_car =
        {0, 8, 20, 2, 95, 80, 5, 4};
    expect(classic_pairing_rank_better(equal_turns_near_car, fewer_turns),
           "vehicle distance orders candidates after turn count ties");

    const ClassicPairingRank equal_distance_lower_route_score =
        {0, 6, 20, 2, 75, 120, 6, 5};
    expect(classic_pairing_rank_better(equal_distance_lower_route_score,
                                       equal_turns_near_car),
           "route score breaks ties after turns and real travel distance");

    const ClassicPairingRank equal_route_better_mixed =
        {0, 6, 20, 2, 75, 110, 7, 6};
    expect(classic_pairing_rank_better(equal_route_better_mixed,
                                       equal_distance_lower_route_score),
           "mixed score applies after turns, distance, and route score tie");
}

void test_assigned_pair_sequence_uses_vehicle_distance_first() {
    const ClassicSequenceRank fewer_turns = {0, 12, 24, 2, 40, 5, 4, 2};
    const ClassicSequenceRank more_turns = {0, 3, 8, 4, 30, 4, 1, 3};
    expect(classic_sequence_rank_better(more_turns, fewer_turns),
           "after assignment, task order minimizes vehicle travel first");

    const ClassicSequenceRank equal_travel_lower_route_score =
        {0, 14, 8, 2, 25, 7, 5, 4};
    expect(classic_sequence_rank_better(equal_travel_lower_route_score,
                                        fewer_turns),
           "route score breaks equal-turn and distance sequence ties");

    const ClassicSequenceRank equal_route_better_mixed =
        {0, 16, 8, 2, 25, 6, 8, 5};
    expect(classic_sequence_rank_better(equal_route_better_mixed,
                                        equal_travel_lower_route_score),
           "mixed score breaks ties after turns, distance, and route score");

    const ClassicSequenceRank incoherent_fewer_turns =
        {2, 1, 5, 0, 8, 1, 0, 0};
    expect(classic_sequence_rank_better(incoherent_fewer_turns,
                                        more_turns),
           "route-shape costs cannot override shorter vehicle travel");
}

void test_infeasible_and_saturated_candidates() {
    const ClassicRouteHorizonRank feasible = rank(true, 20, 30, 4, 1, 1);
    const ClassicRouteHorizonRank infeasible = rank(false, 1, 1, 0, 0, 0);
    expect(classic_route_horizon_rank_better(feasible, infeasible, 999999),
           "a feasible suffix always beats an infeasible candidate");
    expect(classic_route_horizon_total(rank(true, 999998, 50, 0, 0, 0),
                                       999999) == 999999,
           "vehicle totals saturate at planner infinity");
}

void test_stable_ties_follow_mixed_then_runtime_order() {
    const ClassicRouteHorizonRank lower_mixed = rank(true, 12, 8, 3, 4, 4);
    const ClassicRouteHorizonRank higher_mixed = rank(true, 12, 8, 7, 0, 0);
    expect(classic_route_horizon_rank_better(lower_mixed,
                                             higher_mixed,
                                             999999),
           "mixed execution score breaks equal-distance ties");

    const ClassicRouteHorizonRank earlier = rank(true, 12, 8, 3, 2, 5);
    const ClassicRouteHorizonRank later = rank(true, 12, 8, 3, 3, 0);
    expect(classic_route_horizon_rank_better(earlier, later, 999999),
           "runtime box order is the stable final tie-break");
}

void test_route_quality_is_distance_then_shape_tiebreaks() {
    const ClassicRouteHorizonRank shorter_with_more_shape_cost =
        rank(true, 10, 10, 80, 4, 4, 8, 200);
    const ClassicRouteHorizonRank longer_clean_route =
        rank(true, 11, 10, 1, 0, 0, 0, 0);
    expect(classic_route_horizon_rank_better(shorter_with_more_shape_cost,
                                             longer_clean_route,
                                             999999),
           "shorter vehicle travel remains primary over turns and shape");

    const ClassicRouteHorizonRank equal_distance_fewer_turns =
        rank(true, 10, 10, 90, 3, 3, 1, 100);
    const ClassicRouteHorizonRank equal_distance_more_turns =
        rank(true, 10, 10, 1, 1, 1, 2, 0);
    expect(classic_route_horizon_rank_better(equal_distance_fewer_turns,
                                             equal_distance_more_turns,
                                             999999),
           "vehicle turns remain the first equal-distance tie break");

    const ClassicRouteHorizonRank equal_turns_safer_box_route =
        rank(true, 10, 10, 90, 5, 5, 2, 8);
    const ClassicRouteHorizonRank equal_turns_riskier_box_route =
        rank(true, 10, 10, 1, 0, 0, 2, 16);
    expect(classic_route_horizon_rank_better(equal_turns_safer_box_route,
                                             equal_turns_riskier_box_route,
                                             999999),
           "box-route penalties apply only after distance and turns tie");
}

void test_route_horizon_uses_incoherence_only_after_vehicle_distance() {
    const ClassicRouteHorizonRank coherent =
        rank(true, 16, 16, 8, 4, 4, 5, 20, 0);
    const ClassicRouteHorizonRank shorter_incoherent =
        rank(true, 10, 10, 1, 0, 0, 0, 0, 2);
    expect(classic_route_horizon_rank_better(
               shorter_incoherent, coherent, 999999),
           "bounded root ranking cannot trade vehicle distance for box shape");
}

void test_completion_quality_uses_the_same_lexicographic_rule() {
    const ClassicCompletionRank shorter = {20, 5, 100, 50, 2, 3};
    const ClassicCompletionRank longer = {21, 0, 0, 0, 0, 0};
    expect(classic_completion_rank_better(shorter, longer),
           "completion ranking keeps travelled vehicle distance primary");

    const ClassicCompletionRank fewer_turns = {20, 2, 100, 50, 4, 4};
    const ClassicCompletionRank more_turns = {20, 3, 0, 0, 0, 0};
    expect(classic_completion_rank_better(fewer_turns, more_turns),
           "greedy completion converges to fewer equal-distance turns");
}

void test_vehicle_direction_index_covers_axis_and_diagonal_segments() {
    expect(classic_vehicle_direction_index(0, 0) == -1,
           "stationary actions have no route direction");
    expect(classic_vehicle_direction_index(-4, 0) !=
               classic_vehicle_direction_index(-4, 4),
           "axis and diagonal movement are distinct directions");
    expect(classic_vehicle_direction_index(-1, 1) ==
               classic_vehicle_direction_index(-5, 3),
           "same diagonal quadrant keeps one stable direction");
    expect(classic_vehicle_direction_index(-1, 1) !=
               classic_vehicle_direction_index(1, 1),
           "a diagonal row reversal counts as a direction change");
}

void test_remaining_turn_lower_bound_uses_required_push_axes() {
    expect(classic_min_remaining_box_turns(2, 2, 2, 5, -1) == 0,
           "a first straight run needs no prior direction change");
    expect(classic_min_remaining_box_turns(2, 2, 2, 5, 0) == 1,
           "a prior row push must turn before a required column push");
    expect(classic_min_remaining_box_turns(2, 2, 5, 5, -1) == 1,
           "reaching both target axes requires at least one future turn");
    expect(classic_min_remaining_box_turns(2, 2, 5, 5, 1) == 1,
           "an aligned prior push leaves only the cross-axis turn");
    expect(classic_min_remaining_box_turns(2, 2, 5, 5, 0) == 2,
           "pushing opposite the required row direction must first reverse");
    expect(classic_min_remaining_box_turns(5, 5, 5, 5, 3) == 0,
           "a box already on target has no remaining turn lower bound");
}

void test_push_support_reposition_lower_bound_counts_vehicle_work() {
    expect(classic_push_support_reposition_lower_bound(0, 0) == 0,
           "continuing one push direction needs no support reposition");
    expect(classic_push_support_reposition_lower_bound(0, 2) == 2,
           "changing push axes requires at least two vehicle grid cells");
    expect(classic_push_support_reposition_lower_bound(0, 1) == 4,
           "reversing a push requires moving around the box");
    expect(classic_push_support_reposition_lower_bound(-1, 2) == 0,
           "an unknown direction contributes no unsafe lower-bound cost");
}

void test_existing_exact_budget_bounds_general_horizon() {
    expect(classic_route_horizon_depth(8, 3) == 3,
           "large inputs use the existing exact-search depth budget");
    expect(classic_route_horizon_depth(2, 3) == 2,
           "small inputs never search beyond remaining tasks");
    expect(classic_route_horizon_depth(4, 0) == 0,
           "a disabled budget produces no speculative depth");
}

void test_bounded_search_is_reserved_for_large_task_sets() {
    expect(classic_route_horizon_enabled(8, 3),
           "bounded search starts when its suffix exceeds the exact budget");
    expect(classic_route_horizon_enabled(4, 3),
           "the first task count above the exact budget uses bounded search");
    expect(!classic_route_horizon_enabled(3, 3),
           "task sets inside the exact budget retain exact search");
    expect(!classic_route_horizon_enabled(8, 0),
           "a disabled exact-search budget also disables bounded search");
}

void test_bounded_search_keeps_a_uniform_frontier_width() {
    expect(classic_route_candidate_limit(8, 3) == 3,
           "large candidate sets retain the uniform bounded width");
    expect(classic_route_candidate_limit(7, 3) == 3,
           "input size does not silently widen the bounded search");
    expect(classic_route_candidate_limit(6, 3) == 3,
           "the boundary itself retains the exact-search budget width");
    expect(classic_route_candidate_limit(2, 3) == 2,
           "small candidate sets retain every candidate");
    expect(classic_route_candidate_limit(8, 0) == 0,
           "a disabled budget produces an empty bounded beam");
}

void test_progress_prefix_requires_strict_complete_route_saving() {
    const ClassicProgressPrefixRank shorter =
        progress_prefix_rank(true, 4, 20, 6, 1, 2);
    const ClassicProgressPrefixRank equal =
        progress_prefix_rank(true, 5, 20, 3, 0, 0);

    expect(classic_progress_prefix_improves(shorter, 25, 999999),
           "a staging prefix is allowed when it shortens total vehicle distance");
    expect(!classic_progress_prefix_improves(equal, 25, 999999),
           "an equal-distance staging prefix cannot add an unnecessary task");
}

void test_verified_first_improvement_requires_two_proven_routes() {
    const int infinity = 999999;
    expect(classic_verified_first_improvement_acceptable(
               true, 48, true, 52, false, infinity),
           "a fully predicted candidate may replace a longer complete baseline");
    expect(classic_verified_first_improvement_acceptable(
               true, 48, false, infinity, true, infinity),
           "a baseline pruned at candidate plus one proves strict improvement");
    expect(!classic_verified_first_improvement_acceptable(
               true, 48, true, 48, false, infinity),
           "an equal complete route is not an improvement");
    expect(!classic_verified_first_improvement_acceptable(
               true, 48, false, infinity, false, infinity),
           "an unknown baseline cannot authorize a timed partial result");
    expect(!classic_verified_first_improvement_acceptable(
               false, 48, true, 52, false, infinity),
           "an incomplete candidate is never eligible");
}

void test_progress_prefix_rejects_infeasible_and_saturated_routes() {
    expect(!classic_progress_prefix_improves(
               progress_prefix_rank(false, 1, 1, 0, 0, 0),
               10,
               999999),
           "an infeasible staging suffix is rejected");
    expect(!classic_progress_prefix_improves(
               progress_prefix_rank(true, 999998, 50, 0, 0, 0),
               999999,
               999999),
           "a saturated staging route cannot be selected");
}

void test_progress_prefix_recovery_ranking_is_distance_then_stable() {
    const ClassicProgressPrefixRank current =
        progress_prefix_rank(true, 4, 20, 8, 2, 3, 2);
    const ClassicProgressPrefixRank shorter =
        progress_prefix_rank(true, 6, 15, 20, 4, 4, 6);
    const ClassicProgressPrefixRank longer_with_fewer_turns =
        progress_prefix_rank(true, 3, 23, 1, 0, 0, 0);
    const ClassicProgressPrefixRank equal_lower_mixed =
        progress_prefix_rank(true, 5, 19, 3, 5, 5, 2);
    const ClassicProgressPrefixRank equal_stable =
        progress_prefix_rank(true, 5, 19, 8, 1, 7, 2);

    expect(classic_progress_prefix_rank_better(
               shorter, current, 30, 10, 999999),
           "recovery pre-ranking keeps approximate vehicle distance primary");
    expect(!classic_progress_prefix_rank_better(longer_with_fewer_turns,
                                                current,
                                                30,
                                                10,
                                                999999),
           "fewer turns cannot authorize a longer recovery route");
    expect(classic_progress_prefix_rank_better(equal_lower_mixed,
                                               current,
                                               30,
                                               10,
                                               999999),
           "mixed score breaks equal-turn and distance ties");
    expect(classic_progress_prefix_rank_better(equal_stable,
                                               current,
                                               30,
                                               10,
                                               999999),
           "runtime order is the final staged-route tie-break");
}

void test_progress_complete_route_ranking_is_distance_then_stable_order() {
    const ClassicProgressPrefixRank current =
        progress_prefix_rank(true, 4, 20, 8, 2, 3, 2);
    const ClassicProgressPrefixRank shorter =
        progress_prefix_rank(true, 6, 15, 20, 4, 4, 6);
    const ClassicProgressPrefixRank longer_with_fewer_turns =
        progress_prefix_rank(true, 3, 23, 1, 0, 0, 0);

    expect(classic_progress_complete_vehicle_route_rank_better(
               shorter, current, 999999),
           "a proved shorter complete vehicle route beats fewer turns");
    expect(!classic_progress_complete_vehicle_route_rank_better(
                longer_with_fewer_turns, current, 999999),
           "fewer turns cannot override longer proved vehicle travel");

    const ClassicProgressPrefixRank equal_total_fewer_turns =
        progress_prefix_rank(true, 5, 19, 0, 9, 9, 9);
    expect(!classic_progress_complete_vehicle_route_rank_better(
                equal_total_fewer_turns, current, 999999),
           "an equal vehicle route uses stable runtime order, not partial-route turns");
}

void test_progress_prefix_can_recover_infeasible_baseline() {
    const ClassicProgressPrefixRank recovered =
        progress_prefix_rank(true, 4, 21, 9, 1, 2);
    const ClassicProgressPrefixRank no_recovery =
        progress_prefix_rank(false, 999999, 999999, 999999, 9, 9);

    expect(classic_progress_prefix_rank_better(recovered,
                                               no_recovery,
                                               999999,
                                               999999),
           "a finite staged tail should recover an infeasible baseline");
    expect(!classic_progress_prefix_improves(
               progress_prefix_rank(true, 999998, 50, 0, 0, 0),
               999999,
               999999),
           "an infeasible baseline must still reject saturated staging");
}

void test_progress_prefix_must_change_the_next_task() {
    expect(!classic_progress_prefix_changes_task_order(4, 7, 4, 7),
           "immediately resuming the same box-target route is not staging");
    expect(classic_progress_prefix_changes_task_order(4, 7, 5, 7),
           "staging may hand control to another box");
    expect(classic_progress_prefix_changes_task_order(4, 7, 4, 8),
           "staging may deliberately change the selected target");
}

void test_progress_prefix_searches_once_per_completion_epoch() {
    expect(classic_progress_prefix_search_needed(true, false, 8),
           "an eight-box completing route remains comparable with a staged exchange");
    expect(!classic_progress_prefix_search_needed(false, true, 8),
           "only one staging prefix is allowed before completion");
    expect(classic_progress_prefix_search_needed(false, false, 9),
           "prefix recovery remains available when no completion route exists");
    expect(classic_progress_prefix_search_needed(true, false, 16),
           "complete-route comparison has no fixture-sized box-count gate");
    expect(!classic_progress_prefix_search_needed(true, false, 0),
           "an empty task set does not search for a progress prefix");
}

void test_progress_baseline_includes_complete_executable_matching() {
    expect(classic_progress_has_executable_baseline(true, 0, 8),
           "a selected joint plan is an executable completion baseline");
    expect(classic_progress_has_executable_baseline(false, 8, 8),
           "a complete executable matching still requires strict route comparison");
    expect(!classic_progress_has_executable_baseline(false, 7, 8),
           "an incomplete matching may use progress-prefix recovery semantics");
    expect(!classic_progress_has_executable_baseline(false, 0, 0),
           "an empty task set does not invent a completion baseline");
}

void test_progress_prefix_compares_complete_vehicle_routes() {
    expect(classic_progress_completion_prefix_improves_vehicle_route(
               true, 20, 3, true, 14, 999999),
           "a three-step prefix plus fourteen-step suffix beats a twenty-step baseline");
    expect(!classic_progress_completion_prefix_improves_vehicle_route(
                true, 20, 5, true, 15, 999999),
           "an equal complete vehicle route preserves the baseline");
    expect(!classic_progress_completion_prefix_improves_vehicle_route(
                true, 20, 2, false, 0, 999999),
           "a partial suffix cannot beat a complete baseline");
    expect(!classic_progress_completion_prefix_improves_vehicle_route(
                false, 999999, 4, true, 12, 999999),
           "an unknown baseline cannot prove a strict vehicle-route saving");
}

void test_assignment_cost_is_only_vehicle_distance() {
    expect(classic_assignment_vehicle_cost(17, 999999) == 17,
           "an executable pairing exposes its car distance unchanged");
    expect(classic_assignment_vehicle_cost(-1, 999999) == 999999,
           "a negative pairing distance is unavailable");
    expect(classic_assignment_vehicle_cost(999999, 999999) == 999999,
           "planner infinity remains unavailable");
}

void test_optional_frontier_rejects_partial_timing_results() {
    expect(classic_optional_frontier_result_usable(6, 6, false, false),
           "a fully evaluated deterministic frontier may be committed");
    expect(classic_optional_frontier_result_usable(2, 6, true, false),
           "an admissible bound may prove the remaining frontier irrelevant");
    expect(!classic_optional_frontier_result_usable(5, 6, false, false),
           "a partial frontier cannot depend on which candidate ran first");
    expect(!classic_optional_frontier_result_usable(6, 6, true, true),
           "a deadline hit discards the entire optional result");
}

void test_progress_prediction_state_deduplication() {
    expect(classic_progress_prediction_state_same(
               4, 7, 4, 6, 4,
               4, 7, 4, 6, 4),
           "different candidate sources for one physical state are duplicates");
    expect(!classic_progress_prediction_state_same(
               4, 8, 4, 7, 4,
               4, 7, 4, 6, 4),
           "a farther intermediate endpoint remains a distinct prediction");
    expect(!classic_progress_prediction_state_same(
               5, 7, 4, 6, 4,
               4, 7, 4, 6, 4),
           "different boxes are never merged by coordinate coincidence");
}

void test_progress_suffix_dynamic_bound_is_admissible() {
    expect(classic_progress_suffix_bound_excludes_route(12, 31, 43, 999999),
           "a lower bound equal to the exclusive limit proves no improvement");
    expect(!classic_progress_suffix_bound_excludes_route(12, 30, 43, 999999),
           "a route that may still beat the limit remains eligible");
    expect(!classic_progress_suffix_bound_excludes_route(
               12, 31, 999999, 999999),
           "an infinite incumbent never prunes a completion proof");
}

void test_progress_proposal_prefers_reduced_suffix_work_at_equal_total() {
    const ClassicProgressProposalRank farther = {
        true, 20, 11, 9, 3, 5, 40
    };
    const ClassicProgressProposalRank shorter_prefix = {
        true, 20, 13, 7, 2, 4, 30
    };
    expect(classic_progress_proposal_rank_better(
               farther, shorter_prefix),
           "equal optimistic totals retain a longer useful prefix when it "
           "reduces more unavoidable suffix work");
    expect(classic_progress_proposal_rank_better(
               {true, 19, 18, 1, 9, 9, 99}, farther),
           "a smaller optimistic complete total remains the primary proposal key");
    expect(!classic_progress_proposal_rank_better(
                {false, 0, 0, 0, 0, 0, 0}, farther),
           "a proposal without a finite relaxed completion is not selected");
}

void test_progress_recovery_requires_a_complete_formal_suffix() {
    expect(classic_progress_complete_proposal_acceptable(
               false, 999999, 4, true, 12, 999999),
           "a recovery root may choose a fully materialized candidate without "
           "inventing a complete no-prefix baseline");
    expect(!classic_progress_complete_proposal_acceptable(
                false, 999999, 4, false, 12, 999999),
           "an incomplete recovery suffix is never accepted");
    expect(classic_progress_complete_proposal_acceptable(
               true, 20, 3, true, 16, 999999),
           "a candidate must strictly shorten an available complete baseline");
    expect(!classic_progress_complete_proposal_acceptable(
                true, 20, 4, true, 16, 999999),
           "an equal complete route preserves the existing scheduler route");
}

void test_progress_candidates_preserve_direction_diversity() {
    expect(classic_progress_direction_slot(-1, 0) == 0,
           "upward staging has its own candidate slot");
    expect(classic_progress_direction_slot(1, 0) == 1,
           "downward staging has its own candidate slot");
    expect(classic_progress_direction_slot(0, -1) == 2,
           "left staging has its own candidate slot");
    expect(classic_progress_direction_slot(0, 1) == 3,
           "right staging has its own candidate slot");
    expect(classic_progress_direction_slot(1, 1) < 0,
           "diagonal pushes are never generated");
}

void test_blocker_chain_continues_only_with_fresh_replanning_inputs() {
    expect(classic_progress_prefix_can_continue_fresh_chain(
               true, false, 4, 2, 1),
           "a blocker completion chain may continue from committed state");
    expect(!classic_progress_prefix_can_continue_fresh_chain(
                false, false, 4, 2, 1),
           "an ordinary prefix remains a rolling replanning boundary");
    expect(!classic_progress_prefix_can_continue_fresh_chain(
                true, true, 4, 2, 1),
           "a displacement chain cannot reuse pre-prefix route geometry");
    expect(!classic_progress_prefix_can_continue_fresh_chain(
                true, false, 4, -1, 1),
           "a blocker chain needs a concrete completion target");
}

void test_safe_prefix_keeps_target_progress_coherent() {
    expect(classic_safe_prefix_preserves_target_progress(
               4, 6, 4, 6, 5, 3, 5, 4, 5, 8),
           "safe prefix may continue the committed box toward its target");
    expect(classic_safe_prefix_preserves_target_progress(
               4, 6, 4, 7, 5, 3, 5, 4, 5, 8),
           "target reassignment remains legal when geometry keeps progressing");
    expect(!classic_safe_prefix_preserves_target_progress(
                4, 6, 4, 6, 5, 4, 5, 3, 5, 8),
           "safe prefix may not move away from its committed target");
    expect(classic_safe_prefix_preserves_target_progress(
               4, 6, 2, 7, 5, 4, 4, 4, 3, 4),
           "a different box starts an independent target-progress chain");
}

void test_route_push_excess_uses_wall_aware_lower_bound() {
    expect(classic_route_push_excess(7, 7, 999999) == 0,
           "a required wall detour is not incoherent");
    expect(classic_route_push_excess(9, 7, 999999) == 2,
           "only pushes beyond the static reverse-push bound are incoherent");
    expect(classic_route_push_excess(5, 999999, 999999) == 0,
           "an unavailable static bound stays conservative");
}

void test_relaxed_assignment_expands_only_on_route_evidence() {
    expect(!classic_relaxed_assignment_edge_requires_expansion(true, 0),
           "a fully materialized zero-excess assignment keeps the fast path");
    expect(classic_relaxed_assignment_edge_requires_expansion(false, 0),
           "an unmaterialized assigned edge requires the full frontier");
    expect(classic_relaxed_assignment_edge_requires_expansion(true, 1),
           "an assigned route with excess pushes requires re-pairing");
}

void test_assignment_cost_uses_mathematical_lexicographic_dominance() {
    const int lower_excess = classic_lexicographic_assignment_cost(
        0, 20, 8, 20, 999999);
    const int higher_excess = classic_lexicographic_assignment_cost(
        1, 0, 8, 20, 999999);
    expect(lower_excess < higher_excess,
           "one excess push dominates every assignment row's static distance");
    expect(classic_lexicographic_assignment_cost(
               999999, 0, 8, 20, 999999) == 999999,
           "infinite primary costs stay unavailable");
}

void test_safe_prefix_target_switch_keeps_push_direction() {
    expect(classic_safe_prefix_target_switch_keeps_direction(
               2, 4, 2, 5, 1, 0, 1, 0),
           "a same-direction target switch keeps a continuous staging run");
    expect(!classic_safe_prefix_target_switch_keeps_direction(
                2, 4, 2, 5, -1, 0, 0, -1),
           "a target switch cannot turn a staged box before completion");
    expect(classic_safe_prefix_target_switch_keeps_direction(
               2, 4, 3, 5, -1, 0, 0, -1),
           "a different box starts an independent staging direction");
}

void test_safe_prefix_does_not_stop_one_push_before_target() {
    expect(classic_safe_prefix_stops_before_target(
               7, 5, 7, 6, 7, 7),
           "an aligned car-box-target boundary must continue the push");
    expect(!classic_safe_prefix_stops_before_target(
               7, 4, 7, 6, 7, 7),
           "a non-adjacent player cannot immediately complete the box");
    expect(!classic_safe_prefix_stops_before_target(
               6, 6, 7, 6, 7, 7),
           "a perpendicular target still requires a reposition");
}

void test_opportunistic_completion_requires_zero_approach_geometry() {
    expect(classic_opportunistic_completion_geometry(
               2, 5, 3, 6, 3, 7, 3, 8, true, true),
           "an adjacent box may complete straight ahead at zero approach cost");
    expect(!classic_opportunistic_completion_geometry(
                2, 2, 3, 6, 3, 7, 3, 8, true, true),
           "the currently routed box is not an opportunistic interruption");
    expect(!classic_opportunistic_completion_geometry(
                2, 5, 3, 5, 3, 7, 3, 8, true, true),
           "a non-adjacent box still needs an approach route");
    expect(!classic_opportunistic_completion_geometry(
                2, 5, 3, 6, 3, 7, 4, 7, true, true),
           "the target must continue the same push direction");
    expect(!classic_opportunistic_completion_geometry(
                2, 5, 3, 6, 3, 7, 3, 8, false, true),
           "an occupied target cannot be consumed opportunistically");
}

void test_bounded_frontier_keeps_zero_approach_alternatives() {
    const int inf = 999999;
    const int cost[] = {
         4, 30, 40, 50,
        30,  5,  2, 40,
        40, 30,  6, 50,
         3, 40, 50,  7
    };
    const int assignment[] = {0, 1, 2, 3};
    const int box_order[] = {10, 11, 12, 13};
    const int target_order[] = {20, 21, 22, 23};
    bool zero_approach[16] = {};
    zero_approach[0 * 4 + 0] = true;
    zero_approach[1 * 4 + 2] = true;
    zero_approach[3 * 4 + 0] = true;
    ClassicBoundedCandidatePair candidates[8];

    const int count = classic_collect_bounded_candidate_frontier(
        cost, 4, 4, 4, inf, assignment,
        box_order, target_order, zero_approach,
        candidates, 8);

    expect(count == 6,
           "bounded frontier keeps assigned edges plus distinct zero-approach alternatives");
    int priority_count = 0;
    bool has_assigned[4] = {};
    bool has_first_alternative = false;
    bool has_second_alternative = false;
    for (int i = 0; i < count; ++i) {
        if (candidates[i].zero_approach) ++priority_count;
        if (candidates[i].target == assignment[candidates[i].row]) {
            has_assigned[candidates[i].row] = true;
        }
        has_first_alternative |=
            candidates[i].row == 1 && candidates[i].target == 2;
        has_second_alternative |=
            candidates[i].row == 3 && candidates[i].target == 0;
        if (i > 0 && !candidates[i - 1].zero_approach) {
            expect(!candidates[i].zero_approach,
                   "zero-approach alternatives precede ordinary bounded candidates");
        }
    }
    expect(priority_count == 3,
           "an assigned zero-approach edge is de-duplicated rather than inserted twice");
    for (int i = 0; i < 4; ++i) {
        expect(has_assigned[i],
               "augmenting the frontier preserves every Hungarian-assigned task");
    }
    expect(has_first_alternative && has_second_alternative,
           "all distinct zero-approach pairings reach full suffix evaluation");
}

void test_opportunistic_target_reservation_tracks_its_owner() {
    expect(!classic_opportunistic_target_is_reserved_for_other_box(
               4, 7, 7, 4, 9, 6),
           "the staged box may complete its own reserved target before the blocker");
    expect(classic_opportunistic_target_is_reserved_for_other_box(
               5, 7, 7, 4, 9, 6),
           "an unrelated box cannot steal the staged box target");
    expect(!classic_opportunistic_target_is_reserved_for_other_box(
               6, 9, 7, 4, 9, 6),
           "the blocker may complete its own reserved target");
    expect(classic_opportunistic_target_is_reserved_for_other_box(
               4, 9, 7, 4, 9, 6),
           "the staged box cannot steal the blocker target");
    expect(!classic_opportunistic_target_is_reserved_for_other_box(
               3, 5, 7, 4, 9, 6),
           "an unrelated free target remains available to any box");
}

void test_opportunistic_completion_ranks_the_remaining_assignment() {
    const ClassicOpportunisticCompletionRank expensive = {
        true, 19, 1, 0
    };
    const ClassicOpportunisticCompletionRank cheap = {
        true, 7, 4, 3
    };
    const ClassicOpportunisticCompletionRank stable = {
        true, 7, 2, 1
    };
    const ClassicOpportunisticCompletionRank infeasible = {
        false, 0, 0, 0
    };

    expect(classic_opportunistic_completion_rank_better(cheap, expensive),
           "an immediate completion keeps the cheaper feasible remainder");
    expect(classic_opportunistic_completion_rank_better(stable, cheap),
           "equal remainders use stable box and target order");
    expect(!classic_opportunistic_completion_rank_better(infeasible, stable),
           "an infeasible remainder never wins an immediate completion");
}

void test_bomb_completion_prefix_compares_complete_vehicle_routes() {
    expect(classic_bomb_completion_prefix_strictly_shortens_vehicle_route(
               true, 113, true, 109, 999999),
           "a completion prefix may interrupt a bomb route only when the complete car route is shorter");
    expect(!classic_bomb_completion_prefix_strictly_shortens_vehicle_route(
                true, 109, true, 109, 999999),
           "equal complete car routes preserve the existing bomb plan");
    expect(!classic_bomb_completion_prefix_strictly_shortens_vehicle_route(
                false, 999999, true, 80, 999999),
           "a missing baseline completion proof cannot justify changing the bomb plan");
    expect(!classic_bomb_completion_prefix_strictly_shortens_vehicle_route(
                true, 120, false, 0, 999999),
           "a partial candidate route cannot win a complete-route comparison");
}

void test_deferred_safe_prefix_append_keeps_decision_boundaries() {
    expect(classic_deferred_safe_prefix_can_append(
               2, 2, 1, 0, 1, 0, true, true, false),
           "a confirmed same-box straight continuation may share one command");
    expect(!classic_deferred_safe_prefix_can_append(
                2, 3, 1, 0, 1, 0, true, true, false),
           "a task switch flushes the deferred command");
    expect(!classic_deferred_safe_prefix_can_append(
                2, 2, 1, 0, 0, 1, true, true, false),
           "a direction change flushes the deferred command");
    expect(!classic_deferred_safe_prefix_can_append(
                2, 2, 1, 0, 1, 0, false, true, false),
           "an approach move remains a physical command boundary");
    expect(!classic_deferred_safe_prefix_can_append(
                2, 2, 1, 0, 1, 0, true, false, false),
           "a non-push action remains a physical command boundary");
    expect(classic_deferred_safe_prefix_can_append(
               2, 2, 1, 0, 1, 0, true, true, true),
           "a completion chosen by the next full replan may share one command");
}

void test_blocker_staging_geometry_uses_general_relative_invariants() {
    const int directions[4][2] = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1}
    };

    for (int blocker_row = 3; blocker_row <= 7; blocker_row += 2) {
        for (int blocker_col = 4; blocker_col <= 10; blocker_col += 3) {
            for (int d = 0; d < 4; ++d) {
                const int dr = directions[d][0];
                const int dc = directions[d][1];
                const int staging_row = blocker_row + dr;
                const int staging_col = blocker_col + dc;
                const int target_row = staging_row + 3 * dr;
                const int target_col = staging_col + 3 * dc;

                expect(classic_progress_blocker_staging_geometry(
                           staging_row - dc * 2,
                           staging_col - dr * 2,
                           target_row,
                           target_col,
                           blocker_row,
                           blocker_col,
                           dr,
                           dc),
                       "a collinear staging run may wait for a target-reducing support cell");

                expect(!classic_progress_blocker_staging_geometry(
                           staging_row + 1,
                           staging_col + 1,
                           target_row,
                           target_col,
                           blocker_row,
                           blocker_col,
                           dr,
                           dc),
                       "a diagonal approach is not a continuous straight push prefix");

                expect(!classic_progress_blocker_staging_geometry(
                           staging_row - dc * 2,
                           staging_col - dr * 2,
                           staging_row - 3 * dr,
                           staging_col - 3 * dc,
                           blocker_row,
                           blocker_col,
                           dr,
                           dc),
                       "releasing support must advance rather than retreat from the target");
            }
        }
    }

    expect(!classic_progress_blocker_staging_geometry(
               1, 1, 4, 4, 2, 2, 1, 1),
           "the next push direction must be one cardinal grid step");

    expect(classic_progress_staging_next_push_is_usable(
               true, false, false, false, false),
           "a clear in-bounds destination keeps the blocker staging promise");
    expect(!classic_progress_staging_next_push_is_usable(
                false, false, false, false, false),
           "a staging promise cannot push beyond the map boundary");
    expect(!classic_progress_staging_next_push_is_usable(
                true, true, false, false, false),
           "a wall beyond the staging point invalidates the promised next push");
    expect(!classic_progress_staging_next_push_is_usable(
                true, false, true, false, false),
           "another object beyond staging invalidates the promised next push");
    expect(!classic_progress_staging_next_push_is_usable(
                true, false, false, true, false),
           "a non-target dead end cannot be used as promised staging progress");
    expect(classic_progress_staging_next_push_is_usable(
               true, false, false, true, true),
           "a target remains a legal destination even when geometrically terminal");
}

void test_blocker_displacement_uses_marginal_route_tradeoff() {
    expect(classic_route_marginal_exchange_improves(
               14, 9, 6, 12, 2, 999999),
           "a blocker move is worthwhile when its five-step marginal cost "
           "is smaller than the staged box's eight-step saving");

    expect(!classic_route_marginal_exchange_improves(
               12, 7, 7, 10, 2, 999999),
           "an equal blocker cost and staged-box saving must keep the baseline");

    expect(classic_route_marginal_exchange_improves(
               10, 12, 9, 5, 2, 999999),
           "a shorter blocker remainder is a negative marginal cost");

    expect(!classic_route_marginal_exchange_improves(
               999999, 8, 4, 3, 1, 999999),
           "an unpriced baseline must not authorize a displacement");
}

void test_progress_exchange_uses_one_root_horizon() {
    expect(classic_progress_exchange_root_horizon_depth(3, 3) == 3,
           "an exact-size problem may use its full exact horizon");
    expect(classic_progress_exchange_root_horizon_depth(4, 3) == 1,
           "a four-box exchange must preserve the historical one-level budget");
    expect(classic_progress_exchange_root_horizon_depth(7, 3) == 1,
           "a seven-box exchange must preserve the historical one-level budget");

    expect(classic_route_suffix_horizon_depth(3, 0) == 3,
           "the baseline must use the full root horizon");
    expect(classic_route_suffix_horizon_depth(3, 1) == 2,
           "one completed box must consume one horizon level");
    expect(classic_route_suffix_horizon_depth(3, 2) == 1,
           "two completed boxes must consume two horizon levels");
    expect(classic_route_suffix_horizon_depth(3, 3) == 0,
           "the suffix must stop after the shared root horizon is consumed");
    expect(classic_route_suffix_horizon_depth(2, 3) == 0,
           "completed work beyond the root horizon must saturate at zero");

    expect(!classic_route_suffix_horizon_is_exact(3, 2),
           "a four-box displacement candidate must not search one level "
           "deeper than its three-level baseline");
    expect(!classic_route_suffix_horizon_is_exact(2, 1),
           "a blocker completion chain must not consume more than its "
           "remaining shared horizon");
    expect(classic_route_suffix_horizon_is_exact(2, 2),
           "the suffix may use exact search when it fits inside the "
           "shared horizon");
}

void test_monotone_rewrite_pivots_stay_between_endpoints() {
    expect(classic_route_pivot_on_target_interval(8, 4, 4),
           "the target row is a valid monotone pivot");
    expect(classic_route_pivot_on_target_interval(8, 4, 6),
           "an intermediate row is a valid monotone pivot");
    expect(classic_route_pivot_on_target_interval(8, 4, 8),
           "the start row is a valid monotone pivot");
    expect(!classic_route_pivot_on_target_interval(8, 4, 3),
           "a row beyond the target cannot create a reverse detour");
    expect(classic_route_pivot_on_target_interval(3, 8, 5),
           "the interval helper is direction independent");
    expect(!classic_route_pivot_on_target_interval(3, 8, 9),
           "a column beyond the target cannot create a reverse detour");
}

void test_serial_completion_preserves_executable_matching_frontier() {
    const int inf = 999999;
    const int before[] = {
        4, inf, inf,
        6, inf, inf,
        inf, inf, inf,
    };
    const int after_unlock[] = {
        5, inf,
        inf, inf,
    };
    const int after_stall[] = {
        inf, inf,
        inf, inf,
    };

    const int before_matching = classic_route_matching_cardinality(
        before, 3, 3, 3, inf);
    const int unlocked_matching = classic_route_matching_cardinality(
        after_unlock, 2, 2, 2, inf);
    const int stalled_matching = classic_route_matching_cardinality(
        after_stall, 2, 2, 2, inf);

    expect(before_matching == 1,
           "shared frontier targets count once in maximum matching");
    expect(unlocked_matching == 1,
           "consuming one frontier target can expose its serial successor");
    expect(classic_serial_completion_preserves_frontier(
               before_matching, unlocked_matching, 2),
           "a serial completion is progress when matching capacity survives");
    expect(!classic_serial_completion_preserves_frontier(
               before_matching, stalled_matching, 2),
           "a completion that destroys the only executable frontier is rejected");
    expect(classic_serial_completion_preserves_frontier(2, 1, 1),
           "the final remaining task cannot preserve more than one match");
}

void test_serial_frontier_probe_budget_is_uniform_and_bounded() {
    expect(classic_serial_frontier_probe_budget(0, 8) == 0 &&
           classic_serial_frontier_probe_budget(8, -1) == 0,
           "probe budget requires a non-empty task table");
    expect(classic_serial_frontier_probe_budget(3, 3) == 2 * 3 * 3,
           "probe budget covers a fixed multiple of the task table");
    expect(classic_serial_frontier_probe_budget(8, 8) == 2 * 8 * 8,
           "probe budget scales only with current task dimensions");
    expect(classic_serial_frontier_probe_budget(16, 16) ==
               CLASSIC_SERIAL_FRONTIER_PROBE_LIMIT,
           "probe budget stays bounded at the largest task table");
    expect(classic_serial_frontier_probe_budget(32, 32) ==
               classic_serial_frontier_probe_budget(16, 16),
           "oversized tables cannot grow the budget past the cap");
}

void test_serial_probe_quota_preserves_later_candidates() {
    expect(classic_serial_candidate_probe_quota(128, 49, 11, 7) == 49,
           "the cheapest candidate may still receive one complete remainder probe");
    expect(classic_serial_candidate_probe_quota(79, 49, 10, 7) == 16,
           "later candidates retain one target row each before the first candidate consumes the budget");
    expect(classic_serial_candidate_probe_quota(7, 49, 1, 7) == 7,
           "the final candidate receives every remaining probe");
    expect(classic_serial_candidate_probe_quota(0, 49, 3, 7) == 0,
           "an exhausted round cannot issue more probes");
}

void test_partial_serial_probe_is_not_an_infeasibility_proof() {
    expect(!classic_serial_probe_proof_complete(7, 49, 0, 2),
           "a partial scan below the required matching remains unknown");
    expect(classic_serial_probe_proof_complete(7, 49, 2, 2),
           "reaching the required matching completes the positive proof early");
    expect(classic_serial_probe_proof_complete(49, 49, 0, 2),
           "scanning every pair completes a negative proof");
}

void test_failed_joint_search_expands_non_hungarian_frontier() {
    expect(classic_should_expand_alternative_frontier(false, 8, 8),
           "a failed joint search must inspect alternatives even with a perfect static matching");
    expect(classic_should_expand_alternative_frontier(false, 5, 8),
           "an incomplete matching keeps its serial-frontier alternatives");
    expect(!classic_should_expand_alternative_frontier(true, 8, 8),
           "a proven joint plan does not pay for redundant alternatives");
}

void test_full_finite_fallback_is_failure_only() {
    expect(classic_should_scan_full_finite_fallback(
               false, 8, false, false, false),
           "bounded candidates that all fail unlock the complete finite frontier");
    expect(!classic_should_scan_full_finite_fallback(
               false, 8, true, false, false),
           "a bounded completion keeps the normal fast path");
    expect(!classic_should_scan_full_finite_fallback(
               false, 8, false, true, false),
           "a safe progress prefix avoids an expensive full scan");
    expect(!classic_should_scan_full_finite_fallback(
               true, 8, false, false, false),
           "joint search success never enters recovery scanning");
}

void test_repeated_safe_prefix_reopens_full_finite_fallback() {
    const bool safe_prefix_found =
        classic_safe_prefix_survives_cycle_check(true, false);
    expect(!safe_prefix_found,
           "a repeated staging transition is not an available safe prefix");
    expect(classic_should_scan_full_finite_fallback(
               false, 8, false, safe_prefix_found, false),
           "cycle suppression reopens untested finite completion edges");
    expect(classic_safe_prefix_survives_cycle_check(true, true),
           "a novel safe prefix retains the low-cost recovery path");
}

void test_goal_precedes_round_budget() {
    expect(!classic_round_budget_exhausted(0, 101, 100),
           "the solved terminal state wins even after the last allowed round");
    expect(classic_round_budget_exhausted(1, 101, 100),
           "unfinished work still respects the uniform total-round budget");
}

void test_alternative_frontier_covers_each_box_and_target() {
    const int inf = 999999;
    const int cost[] = {
        1, 2, 3, inf,
        2, 1, inf, 7,
        3, inf, 1, 8,
        inf, 6, 5, 1,
    };
    const int assignment[] = {0, 1, 2, 3};
    const int box_order[] = {10, 11, 12, 13};
    const int target_order[] = {20, 21, 22, 23};
    ClassicFrontierAlternative alternatives[
        CLASSIC_ROUTE_ALTERNATIVE_FRONTIER_CAPACITY];

    const int count = classic_collect_alternative_frontier(
        cost, 4, 4, 4, inf, assignment, box_order, target_order,
        alternatives, CLASSIC_ROUTE_ALTERNATIVE_FRONTIER_CAPACITY);

    bool row_covered[4] = {};
    bool target_covered[4] = {};
    for (int i = 0; i < count; ++i) {
        row_covered[alternatives[i].row] = true;
        target_covered[alternatives[i].target] = true;
        expect(assignment[alternatives[i].row] != alternatives[i].target,
               "assigned edges must not be duplicated in the recovery frontier");
    }
    for (int i = 0; i < 4; ++i) {
        expect(row_covered[i],
               "every box with a finite alternative receives frontier coverage");
        expect(target_covered[i],
               "every target with a finite alternative receives frontier coverage");
    }
    expect(count > 3,
           "frontier coverage is independent from the three-task exact depth");
}

void test_stall_round_limit_is_uniform_and_bounded() {
    expect(classic_route_stall_round_limit(0) ==
               CLASSIC_ROUTE_STALL_ROUND_BASE,
           "empty task tables still receive the base stall budget");
    expect(classic_route_stall_round_limit(3) ==
               CLASSIC_ROUTE_STALL_ROUND_BASE + 16 * 3,
           "stall budget grows only with the current task count");
    expect(classic_route_stall_round_limit(-5) ==
               classic_route_stall_round_limit(0),
           "invalid task counts fall back to the base stall budget");
    expect(classic_route_stall_round_limit(100000) ==
               CLASSIC_ROUTE_STALL_ROUND_LIMIT,
           "stall budget can never exceed its hard cap");
    expect(classic_route_stall_round_limit(4) <
               classic_route_stall_round_limit(8),
           "more pending tasks allow more consecutive staging rounds");

    expect(classic_route_total_round_limit(8) >
               classic_route_stall_round_limit(8),
           "novel staging states receive a larger independent work budget");
    expect(classic_route_total_round_limit(100000) ==
               CLASSIC_ROUTE_TOTAL_ROUND_LIMIT,
           "the total work budget remains uniformly bounded");
}

}  // namespace

int main() {
    test_total_vehicle_distance_beats_shorter_first_action();
    test_box_route_step_penalty_is_geometry_driven();
    test_box_route_coherence_is_geometry_driven();
    test_static_push_distance_respects_box_support_geometry();
    test_general_pairing_separates_box_work_from_vehicle_approach();
    test_assigned_pair_sequence_uses_vehicle_distance_first();
    test_infeasible_and_saturated_candidates();
    test_stable_ties_follow_mixed_then_runtime_order();
    test_route_quality_is_distance_then_shape_tiebreaks();
    test_route_horizon_uses_incoherence_only_after_vehicle_distance();
    test_completion_quality_uses_the_same_lexicographic_rule();
    test_vehicle_direction_index_covers_axis_and_diagonal_segments();
    test_remaining_turn_lower_bound_uses_required_push_axes();
    test_push_support_reposition_lower_bound_counts_vehicle_work();
    test_existing_exact_budget_bounds_general_horizon();
    test_bounded_search_is_reserved_for_large_task_sets();
    test_bounded_search_keeps_a_uniform_frontier_width();
    test_progress_prefix_requires_strict_complete_route_saving();
    test_verified_first_improvement_requires_two_proven_routes();
    test_progress_prefix_rejects_infeasible_and_saturated_routes();
    test_progress_prefix_recovery_ranking_is_distance_then_stable();
    test_progress_complete_route_ranking_is_distance_then_stable_order();
    test_progress_prefix_can_recover_infeasible_baseline();
    test_progress_prefix_must_change_the_next_task();
    test_progress_prefix_searches_once_per_completion_epoch();
    test_progress_baseline_includes_complete_executable_matching();
    test_progress_prefix_compares_complete_vehicle_routes();
    test_assignment_cost_is_only_vehicle_distance();
    test_optional_frontier_rejects_partial_timing_results();
    test_progress_prediction_state_deduplication();
    test_progress_suffix_dynamic_bound_is_admissible();
    test_progress_proposal_prefers_reduced_suffix_work_at_equal_total();
    test_progress_recovery_requires_a_complete_formal_suffix();
    test_progress_candidates_preserve_direction_diversity();
    test_blocker_chain_continues_only_with_fresh_replanning_inputs();
    test_safe_prefix_keeps_target_progress_coherent();
    test_route_push_excess_uses_wall_aware_lower_bound();
    test_relaxed_assignment_expands_only_on_route_evidence();
    test_assignment_cost_uses_mathematical_lexicographic_dominance();
    test_safe_prefix_target_switch_keeps_push_direction();
    test_safe_prefix_does_not_stop_one_push_before_target();
    test_opportunistic_completion_requires_zero_approach_geometry();
    test_bounded_frontier_keeps_zero_approach_alternatives();
    test_opportunistic_target_reservation_tracks_its_owner();
    test_opportunistic_completion_ranks_the_remaining_assignment();
    test_bomb_completion_prefix_compares_complete_vehicle_routes();
    test_deferred_safe_prefix_append_keeps_decision_boundaries();
    test_blocker_staging_geometry_uses_general_relative_invariants();
    test_blocker_displacement_uses_marginal_route_tradeoff();
    test_progress_exchange_uses_one_root_horizon();
    test_monotone_rewrite_pivots_stay_between_endpoints();
    test_serial_completion_preserves_executable_matching_frontier();
    test_serial_frontier_probe_budget_is_uniform_and_bounded();
    test_serial_probe_quota_preserves_later_candidates();
    test_partial_serial_probe_is_not_an_infeasibility_proof();
    test_failed_joint_search_expands_non_hungarian_frontier();
    test_full_finite_fallback_is_failure_only();
    test_repeated_safe_prefix_reopens_full_finite_fallback();
    test_goal_precedes_round_budget();
    test_alternative_frontier_covers_each_box_and_target();
    test_stall_round_limit_is_uniform_and_bounded();
    if (failures != 0) {
        printf("classic_route_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("classic_route_policy_test: PASS\n");
    return 0;
}

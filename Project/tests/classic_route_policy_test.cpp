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
                             int target_order) {
    ClassicRouteHorizonRank value = {};
    value.feasible = feasible;
    value.exact_distance = exact_distance;
    value.suffix_estimate = suffix_estimate;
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
    expect(!classic_route_horizon_enabled(7, 3),
           "small task sets retain the established greedy and exact policy");
    expect(!classic_route_horizon_enabled(8, 0),
           "a disabled exact-search budget also disables bounded search");
}

void test_bounded_search_widens_only_above_the_large_task_boundary() {
    expect(classic_route_candidate_limit(8, 3) == 5,
           "eight candidates widen by two above the large-task boundary");
    expect(classic_route_candidate_limit(7, 3) == 4,
           "seven candidates widen by one above the large-task boundary");
    expect(classic_route_candidate_limit(6, 3) == 3,
           "the boundary itself retains the exact-search budget width");
    expect(classic_route_candidate_limit(2, 3) == 2,
           "small candidate sets retain every candidate");
    expect(classic_route_candidate_limit(8, 0) == 0,
           "a disabled budget produces an empty bounded beam");
}

}  // namespace

int main() {
    test_total_vehicle_distance_beats_shorter_first_action();
    test_infeasible_and_saturated_candidates();
    test_stable_ties_follow_mixed_then_runtime_order();
    test_existing_exact_budget_bounds_general_horizon();
    test_bounded_search_is_reserved_for_large_task_sets();
    test_bounded_search_widens_only_above_the_large_task_boundary();
    if (failures != 0) {
        printf("classic_route_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("classic_route_policy_test: PASS\n");
    return 0;
}

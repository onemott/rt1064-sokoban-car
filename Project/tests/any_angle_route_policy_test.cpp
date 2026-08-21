#include <stdio.h>

#include "../CODE/any_angle_route_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

AnyAngleRouteScore score(int turns,
                         float length_cm,
                         int physical_segments,
                         int waypoint_count) {
    AnyAngleRouteScore value;
    value.turns = turns;
    value.physical_segments = physical_segments;
    value.length_cm = length_cm;
    value.waypoint_count = waypoint_count;
    value.valid = true;
    return value;
}

void test_distance_precedes_turns() {
    const AnyAngleRouteScore longer_one_turn = score(1, 61.0f, 2, 2);
    const AnyAngleRouteScore shorter_two_turn = score(2, 60.0f, 3, 3);
    expect(any_angle_route_score_better(shorter_two_turn, longer_one_turn),
           "a diagonal rewrite may not trade extra travel for fewer turns");
}

void test_reported_axial_route_beats_diagonal_route() {
    const AnyAngleRouteScore axial = score(1, 60.0f, 2, 2);
    const AnyAngleRouteScore diagonal = score(1, 83.24555f, 2, 2);
    expect(any_angle_route_score_better(axial, diagonal),
           "equal-turn axial stance route wins on physical distance");
}

void test_stable_distance_then_executable_ties() {
    const AnyAngleRouteScore direct = score(0, 56.568542f, 1, 1);
    const AnyAngleRouteScore split = score(0, 56.568542f, 1, 2);
    const AnyAngleRouteScore stopped = score(0, 56.568542f, 2, 1);
    expect(any_angle_route_score_better(direct, split),
           "equal distance and segment count prefer fewer waypoints");
    expect(!any_angle_route_score_better(split, direct),
           "waypoint tie-break cannot displace the direct route");
    expect(any_angle_route_score_better(split, stopped),
           "equal-turn equal-distance routes prefer fewer physical segments");
    expect(any_angle_route_scores_equal(direct, direct),
           "identical route labels compare equal");
}

void test_axial_proof_point_is_conditionally_a_stop() {
    expect(!any_angle_terminal_requires_restart(true, true, false),
           "safe collinear axial approach remains one physical run");
    expect(any_angle_terminal_requires_restart(true, false, false),
           "unsafe complete collinear chord forces a stop");
    expect(any_angle_terminal_requires_restart(true, true, true),
           "mandatory control boundary survives a clear chord");
    expect(!any_angle_terminal_requires_restart(false, false, true),
           "a direction change is a turn, not a same-direction hard stop");
}

void test_turn_window_is_a_hard_geometric_boundary() {
    const AnyAngleTurnWindow window = any_angle_make_turn_window(
        8, 9, 5, 2, 2, 9.0f);
    expect(any_angle_point_in_turn_window(window, 8, 9),
           "the start corner belongs to the turn window");
    expect(any_angle_point_in_turn_window(window, 5, 2),
           "the terminal corner belongs to the turn window");
    expect(any_angle_point_in_turn_window(window, 6, 5),
           "an interior waypoint belongs to the turn window");
    expect(!any_angle_point_in_turn_window(window, 4, 5),
           "a waypoint above the original turn window is rejected");
    expect(!any_angle_point_in_turn_window(window, 6, 10),
           "a waypoint right of the original turn window is rejected");
}

void test_candidate_may_not_add_segments_or_distance() {
    const AnyAngleTurnWindow window = any_angle_make_turn_window(
        8, 9, 5, 2, 2, 9.0f);
    expect(any_angle_candidate_within_original_limits(window, 7.3f, 1),
           "a shorter direct segment is accepted");
    expect(any_angle_candidate_within_original_limits(window, 8.0f, 2),
           "a shorter two-segment replacement is accepted");
    expect(!any_angle_candidate_within_original_limits(window, 8.0f, 3),
           "two original segments may never become three");
    expect(!any_angle_candidate_within_original_limits(window, 9.1f, 2),
           "a rewrite may never exceed the original physical length");
}

void test_physical_45_degree_detection_uses_grid_units() {
    expect(any_angle_is_physical_45(3, 3, 20.0f, 20.0f),
           "equal grid deltas are 45 degrees on square cells");
    expect(!any_angle_is_physical_45(3, 6, 20.0f, 20.0f),
           "up three right six is not 45 degrees");
    expect(any_angle_is_physical_45(2, 4, 40.0f, 20.0f),
           "physical units, not raw grid deltas, define 45 degrees");
}

void test_corner_rewrite_may_not_turn_two_commands_into_three_at_push() {
    expect(!any_angle_candidate_respects_continuation_limit(
               2, -1, 3, 0, 4, true, 0, 1),
           "a two-leg rewrite whose final diagonal cannot merge with push is rejected");
    expect(any_angle_candidate_respects_continuation_limit(
               1, -4, 4, 0, 4, true, 0, 1),
           "a direct diagonal plus push remains within the original two commands");
    expect(any_angle_candidate_respects_continuation_limit(
               2, -1, 3, 0, 4, false, 0, 0),
           "without a following command, two move legs may remain two");
}

void test_corner_rewrite_preserves_the_incoming_command_merge() {
    expect(!any_angle_candidate_respects_boundary_segment_limit(
               1,
               -2, -2, -2, -2,
               -2, 0, 0, -2,
               true, -1, 0,
               false, 0, 0),
           "a direct diagonal may not replace a full straight prefix merged with push");
    expect(!any_angle_candidate_respects_boundary_segment_limit(
               2,
               -1, 0, -1, -2,
               -2, 0, 0, -2,
               true, -1, 0,
               false, 0, 0),
           "a diagonal rewrite may not shorten a straight prefix merged with push");
    expect(any_angle_candidate_respects_boundary_segment_limit(
               2,
               -2, 0, 0, -2,
               -2, 0, 0, -2,
               true, -1, 0,
               false, 0, 0),
           "an unchanged straight prefix merged with push remains admissible");
    expect(!any_angle_candidate_respects_boundary_segment_limit(
               2,
               -1, 1, -1, 3,
               -3, 0, 0, 4,
               true, -1, 0,
               false, 0, 0),
           "a changed first direction may not split an incoming merged command");
    expect(any_angle_candidate_respects_boundary_segment_limit(
               1,
               -2, 2, -2, 2,
               -3, 0, 0, 4,
               false, 0, 0,
               false, 0, 0),
           "without adjacent commands a direct shortcut remains admissible");
}

void test_direct_corner_shortcut_is_selected_when_clear() {
    const AnyAngleGridPoint start = {8, 9};
    const AnyAngleGridPoint corner = {5, 9};
    const AnyAngleGridPoint terminal = {5, 3};
    AnyAngleCornerRoute route = {};
    const bool ok = any_angle_choose_bounded_corner_route(
        start, corner, terminal, 12, 16, 20.0f, 20.0f,
        [](AnyAngleGridPoint, AnyAngleGridPoint) { return true; },
        &route);
    expect(ok && route.valid, "a clear turn window has a bounded shortcut");
    expect(route.segment_count == 1,
           "a clear terminal is selected directly as the only waypoint");
    expect(route.waypoints[0].row == terminal.row &&
           route.waypoints[0].col == terminal.col,
           "the direct route terminates at the original endpoint");
}

void test_blocked_direct_route_uses_at_most_two_bounded_segments() {
    const AnyAngleGridPoint start = {8, 9};
    const AnyAngleGridPoint corner = {5, 9};
    const AnyAngleGridPoint terminal = {5, 3};
    const AnyAngleGridPoint obstacle = {6, 6};
    auto segment_clear = [&](AnyAngleGridPoint from, AnyAngleGridPoint to) {
        return !any_angle_segment_enters_open_expanded_cell(from, to, obstacle);
    };
    AnyAngleCornerRoute route = {};
    const bool ok = any_angle_choose_bounded_corner_route(
        start, corner, terminal, 12, 16, 20.0f, 20.0f,
        segment_clear, &route);
    const AnyAngleTurnWindow window = any_angle_make_turn_window(
        start.row, start.col, terminal.row, terminal.col, 2, 180.0f);
    expect(ok && route.valid, "the original safe L remains a valid fallback");
    expect(route.segment_count > 0 && route.segment_count <= 2,
           "a blocked two-segment corner never becomes three segments");
    for (int i = 0; i < route.segment_count; ++i) {
        expect(any_angle_point_in_turn_window(
                   window, route.waypoints[i].row, route.waypoints[i].col),
               "every emitted waypoint remains in the original turn window");
    }
    expect(any_angle_candidate_within_original_limits(
               window, route.length_cm, route.segment_count),
           "the bounded replacement cannot add travel or segments");
}

}  // namespace

int main() {
    test_distance_precedes_turns();
    test_reported_axial_route_beats_diagonal_route();
    test_stable_distance_then_executable_ties();
    test_axial_proof_point_is_conditionally_a_stop();
    test_turn_window_is_a_hard_geometric_boundary();
    test_candidate_may_not_add_segments_or_distance();
    test_physical_45_degree_detection_uses_grid_units();
    test_corner_rewrite_may_not_turn_two_commands_into_three_at_push();
    test_corner_rewrite_preserves_the_incoming_command_merge();
    test_direct_corner_shortcut_is_selected_when_clear();
    test_blocked_direct_route_uses_at_most_two_bounded_segments();

    if (failures != 0) {
        printf("any-angle route policy: %d failure(s)\n", failures);
        return 1;
    }
    printf("any-angle route policy: all checks passed\n");
    return 0;
}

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

void test_turns_precede_distance() {
    const AnyAngleRouteScore longer_one_turn = score(1, 61.0f, 2, 2);
    const AnyAngleRouteScore shorter_two_turn = score(2, 60.0f, 3, 3);
    expect(any_angle_route_score_better(longer_one_turn, shorter_two_turn),
           "one fewer turn may accept a small distance detour");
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

}  // namespace

int main() {
    test_turns_precede_distance();
    test_reported_axial_route_beats_diagonal_route();
    test_stable_distance_then_executable_ties();
    test_axial_proof_point_is_conditionally_a_stop();

    if (failures != 0) {
        printf("any-angle route policy: %d failure(s)\n", failures);
        return 1;
    }
    printf("any-angle route policy: all checks passed\n");
    return 0;
}

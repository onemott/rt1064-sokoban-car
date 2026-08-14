#include <stdio.h>

#include "../CODE/solver_bomb_mobility_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

void test_required_reachable_route_cannot_be_removed() {
    expect(!solver_required_bomb_route_preserved(true, true, false),
           "box progress cannot remove an available required bomb route");
    expect(solver_required_bomb_route_preserved(true, true, true),
           "box progress may keep an available required bomb route");
}

void test_policy_does_not_create_unrelated_constraints() {
    expect(solver_required_bomb_route_preserved(false, true, false),
           "optional bomb mobility does not block otherwise safe progress");
    expect(solver_required_bomb_route_preserved(true, false, false),
           "the policy preserves existing routes instead of requiring a new one");
}

void test_required_preparation_preserves_push_options_until_route_exists() {
    expect(!solver_required_bomb_progress_preserved(
               true, false, false, 3, 1),
           "a required bomb keeps its preparation options before a route exists");
    expect(solver_required_bomb_progress_preserved(
               true, false, false, 2, 2),
           "equal preparation mobility remains valid");
    expect(solver_required_bomb_progress_preserved(
               true, false, true, 3, 1),
           "a newly completed bomb route may consume preparation mobility");
    expect(!solver_required_bomb_progress_preserved(
               true, true, false, 3, 3),
           "an existing complete bomb route cannot regress to preparation only");
}

}  // namespace

int main() {
    test_required_reachable_route_cannot_be_removed();
    test_policy_does_not_create_unrelated_constraints();
    test_required_preparation_preserves_push_options_until_route_exists();
    if (failures != 0) {
        printf("solver_bomb_mobility_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("solver_bomb_mobility_policy_test: PASS\n");
    return 0;
}

#include <stdio.h>

#include "../CODE/subtask_search_bound_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

void test_strictly_worse_open_bound_can_stop() {
    expect(subtask_direct_bound_exhausted(13, 12, true),
           "a strictly worse open lower bound cannot beat the incumbent");
    expect(!subtask_direct_bound_exhausted(12, 12, true),
           "equal-distance states must remain eligible for tie breaking");
    expect(!subtask_direct_bound_exhausted(11, 12, true),
           "a shorter route candidate must remain eligible");
}

void test_bound_requires_a_valid_vehicle_distance_incumbent() {
    expect(!subtask_direct_bound_exhausted(13, 12, false),
           "mixed-cost search must not use a vehicle-distance bound");
    expect(!subtask_direct_bound_exhausted(13, 999999, true),
           "an infinite incumbent must not terminate search");
    expect(!subtask_direct_bound_exhausted(13, -1, true),
           "an invalid incumbent must not terminate search");
}

void test_turns_first_bound_is_lexicographic() {
    expect(!subtask_turns_first_bound_exhausted(2, 20, 3, 12, true),
           "fewer turns must remain eligible regardless of distance");
    expect(subtask_turns_first_bound_exhausted(4, 8, 3, 12, true),
           "more turns cannot beat the incumbent");
    expect(subtask_turns_first_bound_exhausted(3, 13, 3, 12, true),
           "equal turns with a worse distance lower bound can be pruned");
    expect(!subtask_turns_first_bound_exhausted(3, 12, 3, 12, true),
           "an equal lexicographic bound must remain eligible for tie breaking");
    expect(!subtask_turns_first_bound_exhausted(4, 20, 3, 12, false),
           "non-Classic searches must not use the turns-first bound");
}

}  // namespace

int main() {
    test_strictly_worse_open_bound_can_stop();
    test_bound_requires_a_valid_vehicle_distance_incumbent();
    test_turns_first_bound_is_lexicographic();
    if (failures != 0) {
        printf("subtask_search_bound_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("subtask_search_bound_policy_test: PASS\n");
    return 0;
}

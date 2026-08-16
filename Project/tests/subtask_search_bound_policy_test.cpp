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

}  // namespace

int main() {
    test_strictly_worse_open_bound_can_stop();
    test_bound_requires_a_valid_vehicle_distance_incumbent();
    if (failures != 0) {
        printf("subtask_search_bound_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("subtask_search_bound_policy_test: PASS\n");
    return 0;
}

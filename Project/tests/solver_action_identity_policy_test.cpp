#include <stdio.h>

#include "../CODE/solver_action_identity_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

void test_box_prefix_requires_the_expected_first_push() {
    expect(solver_push_matches_expected_object('A', 'A'),
           "the requested box may start its own prefix");
    expect(!solver_push_matches_expected_object('*', 'A'),
           "a bomb push cannot masquerade as box progress");
    expect(solver_push_matches_expected_object('*', 0),
           "generic callers may accept any first pushed object");
}

void test_cache_rebinds_only_the_root_object() {
    expect(solver_rebind_cached_action_object('A', 'A', 'B') == 'B',
           "the cached root box identity follows the current request");
    expect(solver_rebind_cached_action_object('*', 'A', 'B') == '*',
           "an opportunistically moved bomb keeps its identity");
    expect(solver_rebind_cached_action_object('C', 'A', 'B') == 'C',
           "another moved box keeps its identity");
}

}  // namespace

int main() {
    test_box_prefix_requires_the_expected_first_push();
    test_cache_rebinds_only_the_root_object();
    if (failures != 0) {
        printf("solver_action_identity_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("solver_action_identity_policy_test: PASS\n");
    return 0;
}

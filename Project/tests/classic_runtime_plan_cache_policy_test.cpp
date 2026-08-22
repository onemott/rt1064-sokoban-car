#include <stdio.h>

#include "../CODE/classic_runtime_plan_cache_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

ClassicRuntimePlanKey make_key(point player) {
    ClassicRuntimePlanKey key;
    classic_runtime_plan_key_clear(&key);
    key.format_version = CLASSIC_RUNTIME_PLAN_FORMAT_VERSION;
    key.rule_signature = 0x12345678u;
    key.rows = 12;
    key.cols = 16;
    key.mode = 0;
    key.player_heading = 2;
    key.player = player;
    classic_runtime_plan_key_set_wall(&key, 0, 0, true);
    classic_runtime_plan_key_set_wall(&key, 0, 1, true);
    classic_runtime_plan_key_set_wall(&key, 11, 15, true);
    return key;
}

void test_object_order_is_canonical() {
    ClassicRuntimePlanKey a = make_key(point(5, 2));
    ClassicRuntimePlanKey b = make_key(point(5, 2));

    expect(classic_runtime_plan_key_add_box(&a, point(4, 7), true) &&
               classic_runtime_plan_key_add_box(&a, point(2, 3), true) &&
               classic_runtime_plan_key_add_target(&a, point(8, 9), false) &&
               classic_runtime_plan_key_add_target(&a, point(3, 5), true) &&
               classic_runtime_plan_key_add_bomb(&a, point(7, 1)),
           "first runtime state fits the fixed canonical key");
    expect(classic_runtime_plan_key_add_target(&b, point(3, 5), true) &&
               classic_runtime_plan_key_add_bomb(&b, point(7, 1)) &&
               classic_runtime_plan_key_add_box(&b, point(2, 3), true) &&
               classic_runtime_plan_key_add_target(&b, point(8, 9), false) &&
               classic_runtime_plan_key_add_box(&b, point(4, 7), true),
           "second runtime state fits the fixed canonical key");

    classic_runtime_plan_key_normalize(&a);
    classic_runtime_plan_key_normalize(&b);
    expect(classic_runtime_plan_key_equal(a, b),
           "object enumeration order cannot change a full-state cache hit");
    expect(classic_runtime_plan_key_hash(a) == classic_runtime_plan_key_hash(b),
           "equal canonical states have equal index hashes");
}

void test_player_position_is_part_of_the_exact_key() {
    ClassicRuntimePlanKey a = make_key(point(4, 1));
    ClassicRuntimePlanKey b = make_key(point(5, 1));
    classic_runtime_plan_key_add_box(&a, point(4, 7), true);
    classic_runtime_plan_key_add_box(&b, point(4, 7), true);
    classic_runtime_plan_key_normalize(&a);
    classic_runtime_plan_key_normalize(&b);

    expect(!classic_runtime_plan_key_equal(a, b),
           "different camera-reported car cells must use different plans");

    b.player = a.player;
    b.player_heading = (uint8_t)(a.player_heading + 1u);
    expect(!classic_runtime_plan_key_equal(a, b),
           "different starting headings must not reuse a turn-sensitive plan");
}

void test_every_path_legality_input_is_part_of_the_key() {
    ClassicRuntimePlanKey base = make_key(point(5, 2));
    classic_runtime_plan_key_add_box(&base, point(4, 7), true);
    classic_runtime_plan_key_add_target(&base, point(8, 9), false);
    classic_runtime_plan_key_add_bomb(&base, point(7, 1));
    classic_runtime_plan_key_normalize(&base);

    ClassicRuntimePlanKey changed_wall = base;
    classic_runtime_plan_key_set_wall(&changed_wall, 6, 6, true);
    expect(!classic_runtime_plan_key_equal(base, changed_wall),
           "wall topology changes invalidate a cached plan");

    ClassicRuntimePlanKey changed_target = base;
    changed_target.targets[0].state = 1u;
    expect(!classic_runtime_plan_key_equal(base, changed_target),
           "target consumption changes invalidate a cached plan");

    ClassicRuntimePlanKey changed_bomb = base;
    changed_bomb.bombs[0].pos = point(7, 2);
    expect(!classic_runtime_plan_key_equal(base, changed_bomb),
           "bomb position changes invalidate a cached plan");

    ClassicRuntimePlanKey changed_rule = base;
    changed_rule.rule_signature ^= 1u;
    expect(!classic_runtime_plan_key_equal(base, changed_rule),
           "rule changes invalidate a cached plan");
}

void test_shortest_observed_complete_vehicle_route_wins() {
    expect(classic_runtime_plan_candidate_should_replace(
               false, 0, 0, 120, 80),
           "the first complete route populates an empty slot");
    expect(classic_runtime_plan_candidate_should_replace(
               true, 120, 80, 119, 100),
           "vehicle grid distance outranks action count");
    expect(!classic_runtime_plan_candidate_should_replace(
               true, 120, 80, 121, 20),
           "a shorter encoding cannot replace a shorter vehicle route");
    expect(classic_runtime_plan_candidate_should_replace(
               true, 120, 80, 120, 79),
           "action count is only an equal-distance tie break");
    expect(!classic_runtime_plan_candidate_should_replace(
               true, 120, 80, 120, 80),
           "an identical candidate leaves the stable entry untouched");
}

void test_uniform_storage_bounds() {
    expect(classic_runtime_plan_storage_fits(1, 1, 0),
           "a minimal complete plan fits");
    expect(classic_runtime_plan_storage_fits(
               CLASSIC_RUNTIME_PLAN_MAX_ACTIONS,
               CLASSIC_RUNTIME_PLAN_MAX_CHUNKS,
               CLASSIC_RUNTIME_PLAN_MAX_BOUNDARIES),
           "the declared uniform maxima fit exactly");
    expect(!classic_runtime_plan_storage_fits(
               CLASSIC_RUNTIME_PLAN_MAX_ACTIONS + 1, 1, 0),
           "oversized action streams are not truncated into executable plans");
    expect(!classic_runtime_plan_storage_fits(10, 0, 0),
           "a non-empty action stream requires at least one execution chunk");
}

}  // namespace

int main() {
    expect(CLASSIC_PLAN_PIPELINE_CONTRACT_VERSION == 2u,
           "Classic plan pipeline contract version is migration-visible");
    test_object_order_is_canonical();
    test_player_position_is_part_of_the_exact_key();
    test_every_path_legality_input_is_part_of_the_key();
    test_shortest_observed_complete_vehicle_route_wins();
    test_uniform_storage_bounds();
    if (failures != 0) {
        printf("classic_runtime_plan_cache_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("classic_runtime_plan_cache_policy_test: PASS\n");
    return 0;
}

#include <stdint.h>
#include <stdio.h>
#include <type_traits>

#include "../CODE/planning_cache_state.h"
#include "../CODE/planning_state_transaction.h"

namespace {

struct TestPoint {
    int8_t x;
    int8_t y;
};

struct TestBox {
    char id;
    TestPoint pos;
    bool active;
    bool show_id;
    bool verified;
    bool inferred;
    char real_id;
    bool obs_failed;
    uint8_t obs_attempts;
};

struct TestTarget {
    char id;
    TestPoint pos;
    bool show_id;
    bool verified;
    bool inferred;
    char real_id;
    bool consumed;
    bool obs_failed;
    uint8_t obs_attempts;
};

struct TestMapping {
    char box;
    char target;
    int box_index;
    int target_index;
};

struct TestState {
    TestPoint player;
    TestBox boxes[2];
    TestTarget targets[2];
    TestPoint bombs[2];
    int bomb_count;
    char grid_storage[2][3];
    char* grid[2];
    TestMapping mapping[2];
    int mapping_count;

    TestState() : player{1, 1}, bomb_count(2), mapping_count(1) {
        boxes[0] = {'A', {2, 1}, true, true, false, false, 0, false, 0};
        boxes[1] = {'B', {2, 2}, true, true, false, false, 0, false, 0};
        targets[0] = {'0', {0, 1}, true, false, false, 0, false, false, 0};
        targets[1] = {'1', {0, 2}, true, false, false, 0, false, false, 0};
        bombs[0] = {1, 0};
        bombs[1] = {1, 2};
        for (int row = 0; row < 2; ++row) {
            grid[row] = grid_storage[row];
            for (int col = 0; col < 3; ++col) grid_storage[row][col] = '-';
        }
        grid_storage[0][0] = '#';
        mapping[0] = {'A', '0', 0, 0};
        mapping[1] = {0, 0, -1, -1};
    }
};

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

bool same_point(TestPoint lhs, TestPoint rhs) {
    return lhs.x == rhs.x && lhs.y == rhs.y;
}

template <typename Transaction>
bool fill_six_records_per_level(Transaction* transaction,
                                uint8_t fields[16][6],
                                int level,
                                uint8_t* overflow_field,
                                bool* overflow_rejected_unchanged) {
    typename Transaction::Scope scope(*transaction,
                                      PlanningMutationMode::Simulation);
    if (!scope.valid()) return false;
    for (int field = 0; field < 6; ++field) {
        if (!transaction->assign(scope, &fields[level][field], (uint8_t)1)) {
            return false;
        }
    }
    if (level == 15) {
        const bool rejected =
            !transaction->assign(scope, overflow_field, (uint8_t)1);
        *overflow_rejected_unchanged = rejected && *overflow_field == 0;
        return rejected;
    }
    return fill_six_records_per_level(transaction,
                                      fields,
                                      level + 1,
                                      overflow_field,
                                      overflow_rejected_unchanged);
}

template <typename Transaction>
bool open_scopes_to_depth_limit(Transaction* transaction,
                                int current_depth,
                                bool* next_scope_rejected) {
    typename Transaction::Scope scope(*transaction,
                                      PlanningMutationMode::Simulation);
    if (!scope.valid()) return false;
    if (current_depth == 20) {
        typename Transaction::Scope rejected(
            *transaction, PlanningMutationMode::Simulation);
        *next_scope_rejected = !rejected.valid();
        return *next_scope_rejected;
    }
    return open_scopes_to_depth_limit(transaction,
                                      current_depth + 1,
                                      next_scope_rejected);
}

typedef FixedPlanningStateTransaction<100, 20, 4> SolverSizedTransaction;
static_assert(
    !std::is_copy_constructible<SolverSizedTransaction::Scope>::value,
    "planning transaction scopes must not be copy constructible");
static_assert(
    !std::is_move_constructible<SolverSizedTransaction::Scope>::value,
    "planning transaction scopes must not be move constructible");

template <typename Transaction>
bool simulate_early_return(TestState* state, Transaction* transaction) {
    typename Transaction::Scope scope(*transaction,
                                      PlanningMutationMode::Simulation);
    PlanningStateMutator<Transaction> mutate(*transaction, scope);
    if (!mutate.set_player_position(&state->player, TestPoint{7, 7})) {
        return false;
    }
    if (!mutate.set_box_active(state->boxes, 2, 0, false)) {
        return false;
    }
    return false;
}

void test_normal_rollback_and_explicit_commit() {
    typedef FixedPlanningStateTransaction<16, 4, 16> Transaction;
    TestState state;
    Transaction transaction;

    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(scope.valid(), "simulation scope opens");
        expect(mutate.set_player_position(&state.player, TestPoint{3, 4}),
               "simulation player write succeeds");
        expect(same_point(state.player, TestPoint{3, 4}),
               "simulation write is visible inside scope");
    }
    expect(same_point(state.player, TestPoint{1, 1}),
           "scope destructor rolls simulation back");

    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(mutate.set_player_position(&state.player, TestPoint{5, 6}),
               "committed simulation write succeeds");
        expect(scope.commit(), "explicit commit retains simulation state");
        expect(scope.committed_changed(), "explicit commit reports a change");
    }
    expect(same_point(state.player, TestPoint{5, 6}),
           "explicit commit keeps the written state");
}

void test_repeated_write_restores_scope_entry_value() {
    typedef FixedPlanningStateTransaction<8, 2, 16> Transaction;
    TestState state;
    Transaction transaction;
    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(mutate.set_player_position(&state.player, TestPoint{2, 2}),
               "first repeated write succeeds");
        expect(mutate.set_player_position(&state.player, TestPoint{3, 3}),
               "second repeated write succeeds");
        expect(mutate.set_player_position(&state.player, TestPoint{4, 4}),
               "third repeated write succeeds");
        expect(transaction.record_count() == 1,
               "same address is recorded once per scope");
        expect(transaction.max_record_count() == 1,
               "record high-water mark tracks deduplicated storage");
    }
    expect(same_point(state.player, TestPoint{1, 1}),
           "repeated writes restore the scope entry value");
}

void test_component_positions_and_recursive_capacity_bound() {
    typedef SolverSizedTransaction Transaction;
    TestState state;
    Transaction transaction;

    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(mutate.set_player_position_components(
                   &state.player, TestPoint{7, 8}),
               "component player mutation succeeds");
        expect(mutate.set_box_position_components(
                   state.boxes, 2, 0, TestPoint{5, 6}),
               "component box mutation succeeds");
        expect(transaction.record_count() == 4,
               "two component positions use four trivial scalar records");
    }
    expect(same_point(state.player, TestPoint{1, 1}),
           "component player mutation rolls back");
    expect(same_point(state.boxes[0].pos, TestPoint{2, 1}),
           "component box mutation rolls back");

    uint8_t outer_fields[4] = {};
    uint8_t recursive_fields[16][6] = {};
    uint8_t overflow_field = 0;
    bool overflow_rejected_unchanged = false;
    {
        Transaction::Scope outer(transaction, PlanningMutationMode::Simulation);
        expect(outer.valid(), "partial-candidate outer scope opens");
        for (int field = 0; field < 4; ++field) {
            expect(transaction.assign(outer, &outer_fields[field], (uint8_t)1),
                   "partial-candidate outer field write succeeds");
        }
        expect(fill_six_records_per_level(&transaction,
                                          recursive_fields,
                                          0,
                                          &overflow_field,
                                          &overflow_rejected_unchanged),
               "outer four plus sixteen levels of six reach capacity");
        expect(transaction.record_count() == 4,
               "nested rollback leaves only outer records active");
    }
    expect(transaction.max_record_count() == 100,
           "recursive record high-water mark reaches exact audited bound");
    expect(transaction.max_depth() == 17,
           "partial candidate plus recursive tasks reaches depth seventeen");
    expect(transaction.overflow_count() == 1,
           "the one-hundred-and-first record increments overflow diagnostics");
    expect(overflow_rejected_unchanged && overflow_field == 0,
           "the one-hundred-and-first write is rejected before mutation");
    bool all_fields_rolled_back = true;
    for (int field = 0; field < 4; ++field) {
        if (outer_fields[field] != 0) all_fields_rolled_back = false;
    }
    for (int level = 0; level < 16; ++level) {
        for (int field = 0; field < 6; ++field) {
            if (recursive_fields[level][field] != 0) {
                all_fields_rolled_back = false;
            }
        }
    }
    expect(all_fields_rolled_back,
           "all one hundred accepted fields roll back");

    typedef FixedPlanningStateTransaction<1, 20, 1> DepthTransaction;
    DepthTransaction depth_transaction;
    bool twenty_first_rejected = false;
    expect(open_scopes_to_depth_limit(&depth_transaction,
                                      1,
                                      &twenty_first_rejected),
           "twenty scopes open and the twenty-first is rejected");
    expect(twenty_first_rejected,
           "depth limit rejects the twenty-first active scope");
    expect(depth_transaction.max_depth() == 20,
           "depth high-water mark reaches twenty active scopes");
    expect(depth_transaction.overflow_count() == 1,
           "the rejected twenty-first scope increments overflow diagnostics");
    expect(depth_transaction.depth() == 0,
           "depth-limit exercise rolls every valid scope back");
}

void test_nested_rollback_and_commit_deduplication() {
    typedef FixedPlanningStateTransaction<12, 4, 16> Transaction;
    TestState state;
    Transaction transaction;

    {
        Transaction::Scope outer(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> outer_mutate(transaction, outer);
        expect(outer_mutate.set_player_position(&state.player, TestPoint{2, 2}),
               "outer writes player");
        {
            Transaction::Scope inner(transaction, PlanningMutationMode::Simulation);
            PlanningStateMutator<Transaction> inner_mutate(transaction, inner);
            expect(inner_mutate.set_player_position(&state.player, TestPoint{3, 3}),
                   "inner rewrites outer-recorded player");
        }
        expect(same_point(state.player, TestPoint{2, 2}),
               "inner rollback restores outer value");
        expect(outer.commit(), "outer commit succeeds after inner rollback");
    }
    expect(transaction.max_depth() == 2,
           "depth high-water mark tracks nested scopes");
    expect(same_point(state.player, TestPoint{2, 2}),
           "outer committed value remains");

    state.player = {1, 1};
    {
        Transaction::Scope outer(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> outer_mutate(transaction, outer);
        expect(outer_mutate.set_player_position(&state.player, TestPoint{4, 4}),
               "second outer writes player");
        {
            Transaction::Scope inner(transaction, PlanningMutationMode::Simulation);
            PlanningStateMutator<Transaction> inner_mutate(transaction, inner);
            expect(inner_mutate.set_player_position(&state.player, TestPoint{5, 5}),
                   "inner writes same address before commit");
            expect(inner.commit(), "inner commit succeeds");
        }
        expect(transaction.record_count() == 1,
               "inner commit merges duplicate address into outer journal");
        expect(same_point(state.player, TestPoint{5, 5}),
               "inner committed value is visible to outer scope");
    }
    expect(same_point(state.player, TestPoint{1, 1}),
           "outer rollback restores value from before both scopes");
}

void test_capacity_overflow_fails_closed() {
    typedef FixedPlanningStateTransaction<2, 2, 16> Transaction;
    TestState state;
    Transaction transaction;
    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(mutate.set_player_position(&state.player, TestPoint{8, 8}),
               "first capacity write succeeds");
        expect(mutate.set_box_active(state.boxes, 2, 0, false),
               "second capacity write succeeds");
        expect(!mutate.set_target_consumed(state.targets, 2, 0, true),
               "overflowing write fails before mutation");
        expect(!state.targets[0].consumed,
               "overflowing target field is not written");
        expect(transaction.failed(), "transaction exposes failed state");
        expect(!scope.commit(), "failed scope cannot commit partial state");
    }
    expect(same_point(state.player, TestPoint{1, 1}),
           "overflow rolls prior player write back");
    expect(state.boxes[0].active,
           "overflow rolls prior box write back");
    expect(transaction.overflow_count() == 1,
           "overflow is retained as a diagnostic counter");
    expect(transaction.max_record_count() == 2,
           "overflow high-water mark stops at fixed capacity");
    expect(transaction.depth() == 0, "overflow leaves no active checkpoint");
}

void test_combined_state_rollback() {
    typedef FixedPlanningStateTransaction<48, 4, 16> Transaction;
    TestState state;
    Transaction transaction;
    const TestMapping changed_mapping = {'B', '1', 1, 1};

    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(mutate.set_player_position(&state.player, TestPoint{9, 9}),
               "combined player mutation succeeds");
        expect(mutate.set_box_position(state.boxes, 2, 0, TestPoint{4, 4}),
               "combined box position mutation succeeds");
        expect(mutate.set_box_active(state.boxes, 2, 0, false),
               "combined box active mutation succeeds");
        expect(mutate.set_target_consumed(state.targets, 2, 0, true),
               "combined target mutation succeeds");
        expect(mutate.remove_bomb(state.bombs, &state.bomb_count, 0),
               "combined bomb mutation succeeds");
        expect(mutate.set_wall_cell(state.grid, 2, 3, 0, 1, '#'),
               "combined wall mutation succeeds");
        expect(mutate.set_mapping_entry(state.mapping, 2, 0, changed_mapping),
               "combined mapping mutation succeeds");
        expect(mutate.set_mapping_count(&state.mapping_count, 2),
               "combined mapping count mutation succeeds");
        expect(mutate.set_box_recognition(state.boxes, 2, 1,
                                          'C', false, true, true,
                                          'C', true, 3),
               "combined box recognition mutation succeeds");
        expect(mutate.set_target_recognition(state.targets, 2, 1,
                                             '7', false, true, true,
                                             '7', true, 2),
               "combined target recognition mutation succeeds");
    }

    expect(same_point(state.player, TestPoint{1, 1}), "player rolls back");
    expect(same_point(state.boxes[0].pos, TestPoint{2, 1}), "box position rolls back");
    expect(state.boxes[0].active, "box active rolls back");
    expect(!state.targets[0].consumed, "target consumed rolls back");
    expect(state.bomb_count == 2 && same_point(state.bombs[0], TestPoint{1, 0}),
           "bomb array and count roll back");
    expect(state.grid[0][1] == '-', "wall cell rolls back");
    expect(state.mapping_count == 1 && state.mapping[0].box == 'A',
           "mapping rolls back");
    expect(state.boxes[1].id == 'B' && !state.boxes[1].verified,
           "box recognition rolls back");
    expect(state.targets[1].id == '1' && !state.targets[1].verified,
           "target recognition rolls back");
}

void test_epoch_and_cache_are_separate_from_simulation() {
    typedef FixedPlanningStateTransaction<12, 3, 16> Transaction;
    typedef GoalDistanceCache<2, 3, 2> Cache;
    TestState state;
    Transaction transaction;
    PlanningCommitEpoch epoch;
    Cache cache;
    bool walls[2][3] = {{false, false, false}, {false, false, false}};
    int16_t distances[2][3] = {{0, 1, 2}, {1, 2, 3}};
    int16_t out[2][3] = {};

    expect(cache.store(0, 0, 2, 3, walls, distances), "cache stores geometry A");
    const uint32_t initial_epoch = epoch.committed_version();
    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Simulation);
        expect(transaction.assign(scope, &walls[0][1], true),
               "simulation changes wall geometry");
        cache.invalidate_active_view();
        expect(!cache.lookup(0, 0, 2, 3, walls, out),
               "geometry B misses exact cache");
    }
    cache.invalidate_active_view();
    expect(!walls[0][1], "simulation wall rolls back to geometry A");
    expect(cache.lookup(0, 0, 2, 3, walls, out),
           "A to B to A recovers exact cache hit");
    expect(epoch.committed_version() == initial_epoch,
           "simulation rollback does not advance committed epoch");

    {
        Transaction::Scope scope(transaction, PlanningMutationMode::Committed);
        PlanningStateMutator<Transaction> mutate(transaction, scope);
        expect(mutate.set_player_position(&state.player, TestPoint{2, 2}),
               "first committed player mutation succeeds");
        expect(mutate.set_player_position(&state.player, TestPoint{3, 3}),
               "second committed player mutation succeeds");
        const bool changed = scope.changed();
        expect(scope.commit(), "committed scope retains changes");
        if (changed) epoch.commit_real_state_change();
    }
    expect(epoch.committed_version() == initial_epoch + 1u,
           "multi-field committed transition advances epoch exactly once");
    cache.invalidate_active_view();
    expect(cache.lookup(0, 0, 2, 3, walls, out),
           "entity commit does not contaminate pure-wall cache key");
}

void test_early_return_rolls_back() {
    typedef FixedPlanningStateTransaction<8, 2, 16> Transaction;
    TestState state;
    Transaction transaction;
    expect(!simulate_early_return(&state, &transaction),
           "early-return helper reports failure");
    expect(same_point(state.player, TestPoint{1, 1}),
           "early return rolls player back");
    expect(state.boxes[0].active,
           "early return rolls box state back");
}

}  // namespace

int main() {
    test_normal_rollback_and_explicit_commit();
    test_repeated_write_restores_scope_entry_value();
    test_component_positions_and_recursive_capacity_bound();
    test_nested_rollback_and_commit_deduplication();
    test_capacity_overflow_fails_closed();
    test_combined_state_rollback();
    test_epoch_and_cache_are_separate_from_simulation();
    test_early_return_rolls_back();

    if (failures != 0) {
        printf("planning_state_transaction_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("planning_state_transaction_test: PASS\n");
    return 0;
}

#include <stdint.h>
#include <stdio.h>

#include "../CODE/planning_state_transaction.h"

namespace {

struct TestPoint {
    int8_t x;
    int8_t y;
};

struct TestState {
    TestPoint player;
    TestPoint bombs[4];
    int bomb_count;
    char grid_storage[3][3];
    char* grid[3];

    TestState() : player{7, 7}, bomb_count(4) {
        bombs[0] = {1, 1};
        bombs[1] = {2, 2};
        bombs[2] = {3, 3};
        bombs[3] = {4, 4};
        for (int row = 0; row < 3; ++row) {
            grid[row] = grid_storage[row];
            for (int col = 0; col < 3; ++col) {
                grid_storage[row][col] = '#';
            }
        }
    }
};

typedef FixedPlanningStateTransaction<100, 20, 4> PlanningTransaction;
typedef FixedPlanningStateTransaction<12, 4, 4> BombGridDelta;
typedef FixedPlanningStateTransaction<65, 4, 4> MappingDelta;

struct TestMappingEntry {
    char box;
    char target;
    int box_index;
    int target_index;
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

bool same_state(const TestState& lhs, const TestState& rhs) {
    if (!same_point(lhs.player, rhs.player) ||
        lhs.bomb_count != rhs.bomb_count) {
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        if (!same_point(lhs.bombs[i], rhs.bombs[i])) return false;
    }
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            if (lhs.grid_storage[row][col] != rhs.grid_storage[row][col]) {
                return false;
            }
        }
    }
    return true;
}

template <typename Transaction>
bool fill_recursive_planning_state(Transaction* transaction,
                                   uint8_t fields[16][6],
                                   int level) {
    typename Transaction::Scope scope(*transaction,
                                      PlanningMutationMode::Simulation);
    if (!scope.valid()) return false;
    for (int field = 0; field < 6; ++field) {
        if (!transaction->assign(scope, &fields[level][field], (uint8_t)1)) {
            return false;
        }
    }
    return level == 15 ||
           fill_recursive_planning_state(transaction, fields, level + 1);
}

template <typename Planning, typename Delta>
bool simulate_early_return(TestState* state,
                           Planning* planning,
                           Delta* delta) {
    typename Planning::Scope planning_scope(
        *planning, PlanningMutationMode::Simulation);
    typename Delta::Scope delta_scope(*delta, PlanningMutationMode::Simulation);
    PlanningStateMutator<Planning> state_mutate(*planning, planning_scope);
    PlanningStateMutator<Delta> blast_mutate(*delta, delta_scope);
    if (!state_mutate.set_player_position_components(
            &state->player, TestPoint{8, 8}) ||
        !blast_mutate.remove_bomb_swap_last(
            state->bombs, &state->bomb_count, 0) ||
        !blast_mutate.set_wall_cell(
            state->grid, 3, 3, 1, 1, '-')) {
        return false;
    }
    return false;
}

void test_wall_counts_and_full_state_rollback() {
    const int wall_row[9] = {1, 0, 2, 1, 1, 0, 0, 2, 2};
    const int wall_col[9] = {1, 1, 1, 0, 2, 0, 2, 0, 2};

    for (int wall_count = 0; wall_count <= 4; ++wall_count) {
        TestState state;
        const TestState before = state;
        PlanningTransaction planning;
        BombGridDelta delta;
        {
            PlanningTransaction::Scope planning_scope(
                planning, PlanningMutationMode::Simulation);
            BombGridDelta::Scope delta_scope(
                delta, PlanningMutationMode::Simulation);
            PlanningStateMutator<PlanningTransaction> state_mutate(
                planning, planning_scope);
            PlanningStateMutator<BombGridDelta> blast_mutate(
                delta, delta_scope);
            expect(state_mutate.set_player_position_components(
                       &state.player, TestPoint{9, 9}),
                   "blast player write succeeds");
            expect(blast_mutate.remove_bomb_swap_last(
                       state.bombs, &state.bomb_count, 0),
                   "swap-last bomb removal succeeds");
            for (int wall = 0; wall < wall_count; ++wall) {
                expect(blast_mutate.set_wall_cell(
                           state.grid, 3, 3,
                           wall_row[wall], wall_col[wall], '-'),
                       "four-neighbor wall removal succeeds");
            }
        }
        expect(same_state(state, before),
               "zero-to-four-wall simulation restores full state");
    }

    TestState state;
    const TestState before = state;
    PlanningTransaction planning;
    BombGridDelta delta;
    {
        PlanningTransaction::Scope planning_scope(
            planning, PlanningMutationMode::Simulation);
        BombGridDelta::Scope delta_scope(delta, PlanningMutationMode::Simulation);
        PlanningStateMutator<PlanningTransaction> state_mutate(
            planning, planning_scope);
        PlanningStateMutator<BombGridDelta> blast_mutate(delta, delta_scope);
        expect(state_mutate.set_player_position_components(
                   &state.player, TestPoint{9, 9}),
               "maximum blast player write succeeds");
        expect(blast_mutate.remove_bomb_swap_last(
                   state.bombs, &state.bomb_count, 0),
               "maximum blast bomb removal succeeds");
        for (int wall = 0; wall < 9; ++wall) {
            expect(blast_mutate.set_wall_cell(
                       state.grid, 3, 3,
                       wall_row[wall], wall_col[wall], '-'),
                   "maximum blast wall removal succeeds");
        }
        expect(delta.record_count() == 12,
               "maximum blast reaches exact twelve-record delta bound");
    }
    expect(same_state(state, before),
           "blast to rollback returns complete grid bomb and player state to A");
}

void test_repeated_cell_and_nested_bomb_rollback() {
    TestState state;
    const TestState before = state;
    BombGridDelta delta;
    {
        BombGridDelta::Scope outer(delta, PlanningMutationMode::Simulation);
        PlanningStateMutator<BombGridDelta> outer_mutate(delta, outer);
        expect(outer_mutate.set_wall_cell(state.grid, 3, 3, 1, 1, '-'),
               "first same-cell wall write succeeds");
        expect(outer_mutate.set_wall_cell(state.grid, 3, 3, 1, 1, '#'),
               "second same-cell wall write succeeds");
        expect(outer_mutate.set_wall_cell(state.grid, 3, 3, 1, 1, '-'),
               "third same-cell wall write succeeds");
        expect(outer_mutate.remove_bomb_swap_last(
                   state.bombs, &state.bomb_count, 0),
               "outer bomb removal succeeds");
        const int outer_bomb_count = state.bomb_count;
        const TestPoint outer_bomb = state.bombs[0];
        {
            BombGridDelta::Scope inner(delta, PlanningMutationMode::Simulation);
            PlanningStateMutator<BombGridDelta> inner_mutate(delta, inner);
            expect(inner_mutate.remove_bomb_swap_last(
                       state.bombs, &state.bomb_count, 1),
                   "inner bomb removal succeeds");
            expect(inner_mutate.set_wall_cell(
                       state.grid, 3, 3, 0, 1, '-'),
                   "inner wall removal succeeds");
        }
        expect(state.bomb_count == outer_bomb_count &&
                   same_point(state.bombs[0], outer_bomb),
               "inner rollback restores outer bomb state");
        expect(state.grid[0][1] == '#',
               "inner rollback restores its wall only");
    }
    expect(same_state(state, before),
           "outer rollback restores repeated cell and nested bomb state");
}

void test_combined_peak_capacity_and_early_return() {
    TestState state;
    const TestState before = state;
    PlanningTransaction planning;
    BombGridDelta delta;
    uint8_t recursive_fields[16][6] = {};
    {
        PlanningTransaction::Scope planning_scope(
            planning, PlanningMutationMode::Simulation);
        BombGridDelta::Scope delta_scope(delta, PlanningMutationMode::Simulation);
        PlanningStateMutator<PlanningTransaction> state_mutate(
            planning, planning_scope);
        PlanningStateMutator<BombGridDelta> blast_mutate(delta, delta_scope);
        expect(state_mutate.set_player_position_components(
                   &state.player, TestPoint{9, 9}),
               "bomb outer player write succeeds");
        expect(blast_mutate.remove_bomb_swap_last(
                   state.bombs, &state.bomb_count, 0),
               "bomb outer removal succeeds");
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                expect(blast_mutate.set_wall_cell(
                           state.grid, 3, 3, row, col, '-'),
                       "bomb outer grid write succeeds");
            }
        }
        expect(fill_recursive_planning_state(
                   &planning, recursive_fields, 0),
               "bomb outer plus sixteen planning levels succeeds");
        expect(planning.max_record_count() == 98,
               "bomb plus recursion planning peak is ninety-eight records");
        expect(delta.max_record_count() == 12,
               "bomb grid delta peak remains twelve records");
    }
    expect(same_state(state, before),
           "combined bomb and recursive planning scopes restore state");
    expect(planning.overflow_count() == 0 && delta.overflow_count() == 0,
           "combined legal peak does not overflow either journal");

    expect(!simulate_early_return(&state, &planning, &delta),
           "early-return simulation reports failure");
    expect(same_state(state, before),
           "early return restores grid bomb and player state");
}

void test_delta_overflow_fails_before_write() {
    typedef FixedPlanningStateTransaction<2, 2, 4> SmallDelta;
    TestState state;
    SmallDelta delta;
    {
        SmallDelta::Scope scope(delta, PlanningMutationMode::Simulation);
        PlanningStateMutator<SmallDelta> mutate(delta, scope);
        expect(mutate.set_wall_cell(state.grid, 3, 3, 0, 0, '-'),
               "first delta record succeeds");
        expect(mutate.set_wall_cell(state.grid, 3, 3, 0, 1, '-'),
               "second delta record succeeds");
        expect(!mutate.set_wall_cell(state.grid, 3, 3, 0, 2, '-'),
               "third delta record is rejected");
        expect(state.grid[0][2] == '#',
               "overflowing wall write leaves current value unchanged");
        expect(!scope.commit(), "failed delta scope cannot commit");
    }
    expect(state.grid[0][0] == '#' && state.grid[0][1] == '#',
           "overflow rolls accepted delta writes back");
    expect(delta.overflow_count() == 1,
           "delta overflow increments diagnostics");
}

void test_mapping_capture_rollback_and_commit() {
    TestMappingEntry mapping[16];
    TestMappingEntry original[16];
    for (int i = 0; i < 16; ++i) {
        mapping[i] = {
            (char)('A' + i),
            (char)('0' + (i % 10)),
            i,
            15 - i
        };
        original[i] = mapping[i];
    }
    int mapping_count = 11;
    MappingDelta rollback_delta;
    {
        MappingDelta::Scope scope(
            rollback_delta, PlanningMutationMode::Simulation);
        PlanningStateMutator<MappingDelta> mutate(rollback_delta, scope);
        expect(mutate.capture_mapping_state(mapping, 16, &mapping_count),
               "full mapping capture succeeds");
        expect(rollback_delta.record_count() == 65,
               "mapping capture reaches exact sixty-five-record bound");
        mapping_count = 3;
        for (int i = 0; i < 16; ++i) {
            mapping[i].box = '?';
            mapping[i].target = '!';
            mapping[i].box_index = -1;
            mapping[i].target_index = -2;
        }
    }
    expect(mapping_count == 11,
           "mapping rollback restores count");
    for (int i = 0; i < 16; ++i) {
        expect(mapping[i].box == original[i].box &&
                   mapping[i].target == original[i].target &&
                   mapping[i].box_index == original[i].box_index &&
                   mapping[i].target_index == original[i].target_index,
               "mapping rollback restores every logical field");
    }

    MappingDelta commit_delta;
    {
        MappingDelta::Scope scope(
            commit_delta, PlanningMutationMode::Simulation);
        PlanningStateMutator<MappingDelta> mutate(commit_delta, scope);
        expect(mutate.capture_mapping_state(mapping, 16, &mapping_count),
               "mapping commit capture succeeds");
        mapping_count = 1;
        mapping[0].box = 'Z';
        mapping[0].target = '9';
        mapping[0].box_index = 7;
        mapping[0].target_index = 8;
        expect(scope.commit(), "mapping capture scope commits");
    }
    expect(mapping_count == 1 && mapping[0].box == 'Z' &&
               mapping[0].target == '9' && mapping[0].box_index == 7 &&
               mapping[0].target_index == 8,
           "mapping commit keeps rebuilt state");
}

}  // namespace

int main() {
    test_wall_counts_and_full_state_rollback();
    test_repeated_cell_and_nested_bomb_rollback();
    test_combined_peak_capacity_and_early_return();
    test_delta_overflow_fails_before_write();
    test_mapping_capture_rollback_and_commit();

    if (failures != 0) {
        printf("planning_bomb_grid_transaction_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("planning_bomb_grid_transaction_test: PASS\n");
    return 0;
}

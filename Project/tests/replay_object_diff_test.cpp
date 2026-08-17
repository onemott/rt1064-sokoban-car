#include "../CODE/replay_object_diff.h"

#include <cassert>

struct Cell {
    int row;
    int col;
};

static bool operator==(Cell lhs, Cell rhs) {
    return lhs.row == rhs.row && lhs.col == rhs.col;
}

int main() {
    const Cell before_remove[] = {{5, 9}, {7, 3}, {2, 4}};
    const Cell after_swap_remove[] = {{2, 4}, {7, 3}};
    ReplayObjectSetDiff removed = replay_object_set_diff(
        before_remove, 3, after_swap_remove, 2);
    assert(removed.removed_count == 1);
    assert(removed.added_count == 0);
    assert(removed.removed_index == 0);
    assert(!replay_object_diff_is_single_move(removed));

    const Cell before_push[] = {{5, 8}, {7, 3}};
    const Cell after_push[] = {{5, 9}, {7, 3}};
    ReplayObjectSetDiff moved = replay_object_set_diff(
        before_push, 2, after_push, 2);
    assert(replay_object_diff_is_single_move(moved));
    assert(moved.removed_index == 0);
    assert(moved.added_index == 0);

    const Cell reordered[] = {{7, 3}, {5, 8}};
    assert(replay_object_diff_is_same_set(
        replay_object_set_diff(before_push, 2, reordered, 2)));
    return 0;
}

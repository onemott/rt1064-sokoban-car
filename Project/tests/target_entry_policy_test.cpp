#include "target_entry_policy.h"

#include <cassert>
#include <cstdlib>

static int grid_path_distance(const TargetEntryCell* path, int point_count) {
    int distance = 0;
    for (int i = 1; i < point_count; ++i) {
        distance += std::abs(path[i].row - path[i - 1].row) +
                    std::abs(path[i].col - path[i - 1].col);
    }
    return distance;
}

static int grid_path_direction_changes(const TargetEntryCell* path,
                                       int point_count) {
    int changes = 0;
    int previous_axis = -1;
    for (int i = 1; i < point_count; ++i) {
        const int axis = path[i].row != path[i - 1].row ? 0 : 1;
        if (previous_axis >= 0 && axis != previous_axis) {
            ++changes;
        }
        previous_axis = axis;
    }
    return changes;
}

static void test_typed_target_entry_policy() {
    const int box_type = 0;
    const TargetEntryCell selected = {2, 4};
    const TargetEntryTarget targets[] = {
        {{2, 2}, 1, true},
        {{2, 3}, 0, true},
        {selected, 0, true},
        {{3, 2}, 0, false},
    };

    assert(!target_entry_cell_blocks_box(
        {2, 2}, selected, box_type, targets, 4));
    assert(target_entry_cell_blocks_box(
        {2, 3}, selected, box_type, targets, 4));
    assert(!target_entry_cell_blocks_box(
        {3, 2}, selected, box_type, targets, 4));
    assert(!target_entry_cell_blocks_box(
        selected, selected, box_type, targets, 4));

    const TargetEntryCell selected_path[] = {{2, 2}, {2, 4}};
    const TargetEntryResult first = target_entry_find_first(
        selected_path, 2, box_type, targets, 4);
    assert(first.found);
    assert(first.push_index == 1);
    assert(target_entry_cells_equal(first.cell, selected));

    const TargetEntryCell blocked_path[] = {{2, 2}, {2, 3}, {2, 4}};
    const TargetEntryResult blocked = target_entry_find_first(
        blocked_path, 3, box_type, targets, 4);
    assert(blocked.found);
    assert(blocked.push_index == 1);
    assert(target_entry_cells_equal(blocked.cell, TargetEntryCell{2, 3}));
}

static void test_registry_order_independence() {
    TargetEntryTarget order_a[] = {
        {{4, 3}, 2, false},
        {{1, 5}, 0, true},
        {{1, 2}, 1, true},
    };
    TargetEntryTarget order_b[] = {
        {{1, 2}, 1, true},
        {{4, 3}, 2, false},
        {{1, 5}, 0, true},
    };

    target_entry_sort_targets(order_a, 3);
    target_entry_sort_targets(order_b, 3);
    for (int i = 0; i < 3; ++i) {
        assert(target_entry_state_code(order_a[i]) ==
               target_entry_state_code(order_b[i]));
    }

    const TargetEntryTarget original = {{1, 5}, 0, true};
    const TargetEntryTarget different_type = {{1, 5}, 1, true};
    const TargetEntryTarget unavailable = {{1, 5}, 0, false};
    assert(target_entry_state_code(original) !=
           target_entry_state_code(different_type));
    assert(target_entry_state_code(original) !=
           target_entry_state_code(unavailable));
}

static void test_turns_first_route_ranking() {
    const TargetEntryCell longer_car_path[] = {
        {0, 0}, {0, 2}, {2, 2}, {2, 4},
    };
    const TargetEntryCell shorter_car_path[] = {
        {0, 0}, {2, 0}, {2, 2},
    };
    const int equal_box_push_distance = 4;
    const BoxRouteCost longer_car_route = {
        equal_box_push_distance,
        grid_path_distance(longer_car_path, 4),
        grid_path_direction_changes(longer_car_path, 4),
        0,
    };
    const BoxRouteCost shorter_car_route = {
        equal_box_push_distance,
        grid_path_distance(shorter_car_path, 3),
        grid_path_direction_changes(shorter_car_path, 3),
        0,
    };
    assert(box_route_cost_turns_first_is_better(shorter_car_route,
                                                longer_car_route));
    assert(!box_route_cost_turns_first_is_better(longer_car_route,
                                                 shorter_car_route));

    const BoxRouteCost fewer_turns = {
        equal_box_push_distance,
        longer_car_route.car_grid_distance + 1,
        0,
        0,
    };
    assert(box_route_cost_turns_first_is_better(fewer_turns,
                                                shorter_car_route));
    assert(!box_route_cost_turns_first_is_better(shorter_car_route,
                                                 fewer_turns));

    const BoxRouteCost short_but_reversing = {
        equal_box_push_distance,
        shorter_car_route.car_grid_distance - 1,
        0,
        16,
    };
    assert(box_route_cost_turns_first_is_better(short_but_reversing,
                                                shorter_car_route));
    assert(!box_route_cost_turns_first_is_better(shorter_car_route,
                                                 short_but_reversing));

    const BoxRouteCost equal_turns_with_lower_penalty = {
        equal_box_push_distance + 1,
        shorter_car_route.car_grid_distance,
        shorter_car_route.direction_changes,
        3,
    };
    const BoxRouteCost equal_turns_with_higher_penalty = {
        equal_box_push_distance,
        shorter_car_route.car_grid_distance,
        shorter_car_route.direction_changes,
        16,
    };
    assert(box_route_cost_turns_first_is_better(
        equal_turns_with_lower_penalty, equal_turns_with_higher_penalty));

    assert(box_route_cost_is_better(shorter_car_route, fewer_turns));
}

static void test_vehicle_distance_first_route_ranking() {
    const BoxRouteCost shorter_with_more_turns = {4, 8, 3, 12};
    const BoxRouteCost longer_with_fewer_turns = {4, 9, 0, 0};
    assert(box_route_cost_vehicle_distance_first_is_better(
        shorter_with_more_turns, longer_with_fewer_turns));
    assert(!box_route_cost_vehicle_distance_first_is_better(
        longer_with_fewer_turns, shorter_with_more_turns));

    const BoxRouteCost equal_distance_fewer_turns = {5, 8, 1, 9};
    assert(box_route_cost_vehicle_distance_first_is_better(
        equal_distance_fewer_turns, shorter_with_more_turns));

    const BoxRouteCost equal_distance_lower_penalty = {6, 8, 1, 2};
    assert(box_route_cost_vehicle_distance_first_is_better(
        equal_distance_lower_penalty, equal_distance_fewer_turns));
}

static void test_consumed_same_type_traversable() {
    const int box_type = 0;
    const TargetEntryCell selected = {9, 9};
    const TargetEntryTarget targets[] = {
        {{1, 2}, 0, false},
        {{1, 1}, 0, true},
        {{9, 9}, 0, true},
    };

    assert(!target_entry_cell_blocks_box(
        {1, 2}, selected, box_type, targets, 3));

    const TargetEntryCell path_past_consumed[] = {{1, 2}, {1, 1}, {9, 9}};
    const TargetEntryResult result = target_entry_find_first(
        path_past_consumed, 3, box_type, targets, 3);
    assert(result.found);
    assert(result.push_index == 1);
    assert(target_entry_cells_equal(result.cell, TargetEntryCell{1, 1}));
}

static void test_later_box_can_cross_target_consumed_by_earlier_task() {
    TargetEntryBoxState boxes[] = {
        {{2, 1}, 0, true, true},
        {{3, 1}, 1, true, true},
    };
    TargetEntryTargetState targets[] = {
        {{2, 2}, 0, true, true},
        {{3, 3}, 1, true, true},
    };
    const TargetEntryPush task_spanning_pushes[] = {
        {{2, 1}, {2, 2}},
        {{3, 1}, {3, 2}},
        {{3, 2}, {2, 2}},
        {{2, 2}, {2, 3}},
        {{2, 3}, {3, 3}},
    };

    assert(target_entry_validate_push_sequence(
        boxes,
        2,
        targets,
        2,
        task_spanning_pushes,
        5));
}

static void test_push_sequence_preserves_typed_and_classic_entry_rules() {
    {
        TargetEntryBoxState boxes[] = {{{1, 1}, 0, true, true}};
        TargetEntryTargetState targets[] = {
            {{1, 2}, 1, true, true},
            {{1, 3}, 0, true, true},
        };
        const TargetEntryPush pushes[] = {
            {{1, 1}, {1, 2}},
            {{1, 2}, {1, 3}},
        };
        assert(target_entry_validate_push_sequence(
            boxes, 1, targets, 2, pushes, 2));
    }

    {
        TargetEntryBoxState boxes[] = {{{1, 1}, 0, true, true}};
        TargetEntryTargetState targets[] = {
            {{1, 2}, 0, true, true},
            {{1, 3}, 0, true, true},
        };
        const TargetEntryPush pushes[] = {
            {{1, 1}, {1, 2}},
            {{1, 2}, {1, 3}},
        };
        assert(!target_entry_validate_push_sequence(
            boxes, 1, targets, 2, pushes, 2));
    }

    {
        TargetEntryBoxState boxes[] = {
            {{1, 1}, TARGET_ENTRY_ANY_TYPE, true, true},
        };
        TargetEntryTargetState targets[] = {
            {{1, 2}, TARGET_ENTRY_ANY_TYPE, true, true},
            {{1, 3}, TARGET_ENTRY_ANY_TYPE, true, true},
        };
        const TargetEntryPush pushes[] = {
            {{1, 1}, {1, 2}},
            {{1, 2}, {1, 3}},
        };
        assert(!target_entry_validate_push_sequence(
            boxes, 1, targets, 2, pushes, 2));
    }

    assert(target_entry_validate_push_sequence(
        NULL, 0, NULL, 0, NULL, 0));
}

static void test_uncertain_prefix_never_enters_unresolved_or_matching_target() {
    {
        TargetEntryBoxState box = {{2, 1}, 0, true, true};
        TargetEntryTargetState targets[] = {
            {{2, 2}, TARGET_ENTRY_UNKNOWN_TYPE, true, false},
        };
        const TargetEntryPush pushes[] = {{{2, 1}, {2, 2}}};
        assert(!target_entry_validate_push_sequence(
            &box, 1, targets, 1, pushes, 1));
    }

    {
        TargetEntryBoxState box = {{3, 1}, 0, true, true};
        TargetEntryTargetState targets[] = {
            {{3, 2}, 1, true, true},
        };
        const TargetEntryPush pushes[] = {{{3, 1}, {3, 2}}};
        assert(target_entry_validate_push_sequence(
            &box, 1, targets, 1, pushes, 1));
        assert(box.active);
    }

    {
        TargetEntryBoxState box = {{4, 1}, 0, true, true};
        TargetEntryTargetState targets[] = {
            {{4, 2}, 0, true, true},
        };
        const TargetEntryPush pushes[] = {{{4, 1}, {4, 2}}};
        assert(target_entry_validate_push_sequence(
            &box, 1, targets, 1, pushes, 1));
        assert(!box.active);
    }
}

static void test_forced_anonymous_pair_is_scoped_to_one_box_and_target() {
    const int forced_type = target_entry_forced_pair_type(2);

    {
        TargetEntryBoxState box = {{5, 5}, forced_type, true, true};
        TargetEntryTargetState target = {
            {5, 6}, forced_type, true, true,
        };
        const TargetEntryPush push = {{5, 5}, {5, 6}};
        assert(target_entry_validate_push_sequence(
            &box, 1, &target, 1, &push, 1));
        assert(!box.active);
        assert(!target.available);
    }

    {
        TargetEntryBoxState box = {{6, 5}, forced_type, true, true};
        TargetEntryTargetState unresolved = {
            {6, 6}, TARGET_ENTRY_UNKNOWN_TYPE, true, false,
        };
        const TargetEntryPush push = {{6, 5}, {6, 6}};
        assert(!target_entry_validate_push_sequence(
            &box, 1, &unresolved, 1, &push, 1));
    }

    {
        TargetEntryBoxState unknown_box = {
            {7, 5}, TARGET_ENTRY_UNKNOWN_TYPE, true, false,
        };
        TargetEntryTargetState forced_target = {
            {7, 6}, forced_type, true, true,
        };
        const TargetEntryPush push = {{7, 5}, {7, 6}};
        assert(!target_entry_validate_push_sequence(
            &unknown_box, 1, &forced_target, 1, &push, 1));
    }

    assert(forced_type != target_entry_forced_pair_type(3));
    assert(forced_type != TARGET_ENTRY_UNKNOWN_TYPE);
}

int main() {
    test_typed_target_entry_policy();
    test_registry_order_independence();
    test_turns_first_route_ranking();
    test_vehicle_distance_first_route_ranking();
    test_consumed_same_type_traversable();
    test_later_box_can_cross_target_consumed_by_earlier_task();
    test_push_sequence_preserves_typed_and_classic_entry_rules();
    test_uncertain_prefix_never_enters_unresolved_or_matching_target();
    test_forced_anonymous_pair_is_scoped_to_one_box_and_target();
    return 0;
}

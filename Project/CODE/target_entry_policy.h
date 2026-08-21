#pragma once

/** A grid cell used by the target-entry policy. */
struct TargetEntryCell {
    int row;
    int col;
};

/** A target cell and whether a box can still be delivered into it. */
struct TargetEntryTarget {
    TargetEntryCell cell;
    int type;
    bool available;
};

enum TargetEntryType {
    TARGET_ENTRY_ANY_TYPE = -1,
    TARGET_ENTRY_UNKNOWN_TYPE = -2,
    TARGET_ENTRY_FORCED_PAIR_TYPE_BASE = 16,
};

/** Returns a routing-only type for one anonymous, proven box-target pair. */
inline int target_entry_forced_pair_type(int box_index) {
    return box_index >= 0
         ? TARGET_ENTRY_FORCED_PAIR_TYPE_BASE + box_index
         : TARGET_ENTRY_UNKNOWN_TYPE;
}

/** Metrics used to rank already-safe box routes. */
struct BoxRouteCost {
    int box_push_distance;
    int car_grid_distance;
    int direction_changes;
    /* Classic-only penalty for moving away from the selected target or
     * reversing the box push direction. Zero for Semantic/Bomb routes. */
    int box_direction_penalty;
};

/** The first available target reached by a sequence of box pushes. */
struct TargetEntryResult {
    bool found;
    int push_index;
    int target_index;
    TargetEntryCell cell;
};

/** Mutable box state used to validate a complete sequence of push actions. */
struct TargetEntryBoxState {
    TargetEntryCell cell;
    int type;
    bool active;
    bool completion_known;
};

/** Mutable target state used by complete-plan push validation. */
struct TargetEntryTargetState {
    TargetEntryCell cell;
    int type;
    bool available;
    bool completion_known;
};

/** One unit box displacement in execution order. */
struct TargetEntryPush {
    TargetEntryCell from;
    TargetEntryCell to;
};

/** Returns whether two target-policy cells identify the same grid cell. */
inline bool target_entry_cells_equal(TargetEntryCell lhs, TargetEntryCell rhs) {
    return lhs.row == rhs.row && lhs.col == rhs.col;
}

/** Returns whether a target can consume a box of the supplied type. */
inline bool target_entry_types_match(int box_type, int target_type) {
    return box_type == TARGET_ENTRY_ANY_TYPE ||
           box_type == TARGET_ENTRY_UNKNOWN_TYPE ||
           target_type == TARGET_ENTRY_ANY_TYPE ||
           target_type == TARGET_ENTRY_UNKNOWN_TYPE ||
           box_type == target_type;
}

/** Returns a stable, registry-order-independent code for a target state. */
inline unsigned int target_entry_state_code(TargetEntryTarget target) {
    return ((unsigned int)((target.type + 2) & 0xff) << 24) |
           ((unsigned int)(target.cell.row & 0xff) << 16) |
           ((unsigned int)(target.cell.col & 0xff) << 8) |
           (target.available ? 1u : 0u);
}

/** Keeps the established Semantic/Bomb distance-first route ordering. */
inline bool box_route_cost_is_better(BoxRouteCost candidate,
                                     BoxRouteCost incumbent) {
    const int candidate_effective_distance =
        candidate.car_grid_distance + candidate.box_direction_penalty;
    const int incumbent_effective_distance =
        incumbent.car_grid_distance + incumbent.box_direction_penalty;
    if (candidate_effective_distance != incumbent_effective_distance) {
        return candidate_effective_distance < incumbent_effective_distance;
    }
    if (candidate.direction_changes != incumbent.direction_changes) {
        return candidate.direction_changes < incumbent.direction_changes;
    }
    if (candidate.box_direction_penalty != incumbent.box_direction_penalty) {
        return candidate.box_direction_penalty < incumbent.box_direction_penalty;
    }
    return candidate.box_push_distance < incumbent.box_push_distance;
}

/** Ranks Classic routes by car turns, car travel, then box-route quality. */
inline bool box_route_cost_turns_first_is_better(BoxRouteCost candidate,
                                                 BoxRouteCost incumbent) {
    if (candidate.direction_changes != incumbent.direction_changes) {
        return candidate.direction_changes < incumbent.direction_changes;
    }
    if (candidate.car_grid_distance != incumbent.car_grid_distance) {
        return candidate.car_grid_distance < incumbent.car_grid_distance;
    }
    if (candidate.box_direction_penalty != incumbent.box_direction_penalty) {
        return candidate.box_direction_penalty < incumbent.box_direction_penalty;
    }
    return candidate.box_push_distance < incumbent.box_push_distance;
}


/** Ranks Classic routes by total car travel, then equal-distance quality. */
inline bool box_route_cost_vehicle_distance_first_is_better(
    BoxRouteCost candidate,
    BoxRouteCost incumbent) {
    if (candidate.car_grid_distance != incumbent.car_grid_distance) {
        return candidate.car_grid_distance < incumbent.car_grid_distance;
    }
    if (candidate.direction_changes != incumbent.direction_changes) {
        return candidate.direction_changes < incumbent.direction_changes;
    }
    if (candidate.box_direction_penalty != incumbent.box_direction_penalty) {
        return candidate.box_direction_penalty < incumbent.box_direction_penalty;
    }
    return candidate.box_push_distance < incumbent.box_push_distance;
}

/** Sorts target states canonically by type, coordinate, and availability. */
inline void target_entry_sort_targets(TargetEntryTarget* targets, int target_count) {
    if (!targets || target_count <= 1) return;

    for (int i = 1; i < target_count; ++i) {
        const TargetEntryTarget value = targets[i];
        const unsigned int value_code = target_entry_state_code(value);
        int insert_at = i;
        while (insert_at > 0 &&
               target_entry_state_code(targets[insert_at - 1]) > value_code) {
            targets[insert_at] = targets[insert_at - 1];
            --insert_at;
        }
        targets[insert_at] = value;
    }
}

/**
 * Finds the available target at a cell without depending on registry order.
 */
inline int target_entry_find_available_at(
    TargetEntryCell cell,
    int box_type,
    const TargetEntryTarget* targets,
    int target_count) {
    if (!targets || target_count <= 0) return -1;

    for (int target_index = 0; target_index < target_count; ++target_index) {
        if (targets[target_index].available &&
            target_entry_types_match(box_type, targets[target_index].type) &&
            target_entry_cells_equal(targets[target_index].cell, cell)) {
            return target_index;
        }
    }
    return -1;
}

/**
 * Returns whether a box destination is an available target other than the
 * selected destination. Such a cell cannot be traversed because the box would
 * be delivered there before reaching the selected target.
 */
inline bool target_entry_cell_blocks_box(
    TargetEntryCell cell,
    TargetEntryCell selected_target,
    int box_type,
    const TargetEntryTarget* targets,
    int target_count) {
    if (target_entry_cells_equal(cell, selected_target)) return false;
    return target_entry_find_available_at(
        cell, box_type, targets, target_count) >= 0;
}

/**
 * Finds the first available target reached in push order.
 */
inline TargetEntryResult target_entry_find_first(
    const TargetEntryCell* push_destinations,
    int push_count,
    int box_type,
    const TargetEntryTarget* targets,
    int target_count) {
    TargetEntryResult none = {false, -1, -1, {-1, -1}};
    if (!push_destinations || push_count <= 0) return none;

    for (int push_index = 0; push_index < push_count; ++push_index) {
        const int target_index = target_entry_find_available_at(
            push_destinations[push_index], box_type, targets, target_count);
        if (target_index >= 0) {
            TargetEntryResult result = {
                true,
                push_index,
                target_index,
                push_destinations[push_index],
            };
            return result;
        }
    }
    return none;
}

/** Returns whether a matched target pair is known to complete delivery. */
inline bool target_entry_types_confirm_completion(int box_type,
                                                  int target_type) {
    if (box_type == TARGET_ENTRY_ANY_TYPE ||
        target_type == TARGET_ENTRY_ANY_TYPE) {
        return true;
    }
    if (box_type == TARGET_ENTRY_UNKNOWN_TYPE ||
        target_type == TARGET_ENTRY_UNKNOWN_TYPE) {
        return false;
    }
    return box_type == target_type;
}

/** Applies one push while committing any confirmed delivery. */
inline bool target_entry_apply_push(
    TargetEntryBoxState* boxes,
    int box_count,
    TargetEntryTargetState* targets,
    int target_count,
    TargetEntryPush push) {
    if ((!boxes && box_count > 0) || (!targets && target_count > 0) ||
        box_count < 0 || target_count < 0) {
        return false;
    }

    int box_index = -1;
    for (int b = 0; b < box_count; ++b) {
        if (boxes[b].active &&
            target_entry_cells_equal(boxes[b].cell, push.from)) {
            box_index = b;
            break;
        }
    }
    if (box_index < 0) return false;
    boxes[box_index].cell = push.to;

    int target_index = -1;
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].available &&
            target_entry_types_match(boxes[box_index].type, targets[t].type) &&
            target_entry_cells_equal(push.to, targets[t].cell)) {
            target_index = t;
            break;
        }
    }
    if (target_index < 0) return true;
    if (!boxes[box_index].completion_known ||
        !targets[target_index].completion_known ||
        !target_entry_types_confirm_completion(
            boxes[box_index].type, targets[target_index].type)) {
        return false;
    }

    boxes[box_index].active = false;
    targets[target_index].available = false;
    return true;
}

/** Validates unit push actions while committing deliveries in sequence. */
inline bool target_entry_validate_push_sequence(
    TargetEntryBoxState* boxes,
    int box_count,
    TargetEntryTargetState* targets,
    int target_count,
    const TargetEntryPush* pushes,
    int push_count) {
    if (!pushes && push_count > 0) return false;

    for (int push_index = 0; push_index < push_count; ++push_index) {
        if (!target_entry_apply_push(boxes,
                                     box_count,
                                     targets,
                                     target_count,
                                     pushes[push_index])) {
            return false;
        }
    }
    return true;
}

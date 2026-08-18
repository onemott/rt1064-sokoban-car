#pragma once

#include <stdint.h>

/* Small, dependency-free policy types used when adjacent logical actions are
 * considered for one physical control run. */
struct TaskSpanCell {
    int row;
    int col;
};

enum class TaskSpanMotionKind : uint8_t {
    MOVE = 0,
    PUSH,
    EXPLODE
};

enum class TaskSpanBoundaryReason : uint8_t {
    NONE = 0,
    GEOMETRY,
    DIRECTION,
    PHYSICAL_ENTITY,
    HARD_BOUNDARY,
    TOPOLOGY_CHANGE,
    RETRY_OR_FAILURE
};

struct TaskSpanMotion {
    TaskSpanMotionKind kind;
    TaskSpanCell player_from;
    TaskSpanCell player_to;
    int object_identity;
    TaskSpanCell object_from;
    TaskSpanCell object_to;
};

struct TaskSpanBoundaryDecision {
    bool append_allowed;
    bool physical_merge;
    TaskSpanBoundaryReason reason;
};

struct TaskSpanChainStats {
    int task_count;
    int physical_merge_count;
    int boundary_split_count;
};

enum class TaskSpanSuccessorStrategy : uint8_t {
    EXACT = 0,
    GENERAL
};

inline bool task_span_extension_allowed(bool manual_debug_enabled) {
    return !manual_debug_enabled;
}

inline TaskSpanSuccessorStrategy task_span_successor_strategy(
    int remaining_task_count,
    int exact_search_budget) {
    return remaining_task_count <= exact_search_budget
         ? TaskSpanSuccessorStrategy::EXACT
         : TaskSpanSuccessorStrategy::GENERAL;
}

inline bool task_span_cells_equal(TaskSpanCell lhs, TaskSpanCell rhs) {
    return lhs.row == rhs.row && lhs.col == rhs.col;
}

inline TaskSpanCell task_span_axis_direction(TaskSpanCell from,
                                             TaskSpanCell to) {
    const int dr = to.row - from.row;
    const int dc = to.col - from.col;
    if (dr == 0 && dc == 0) return {0, 0};
    int a = dr < 0 ? -dr : dr;
    int b = dc < 0 ? -dc : dc;
    while (b != 0) {
        const int remainder = a % b;
        a = b;
        b = remainder;
    }
    const int divisor = a > 0 ? a : 1;
    return {dr / divisor, dc / divisor};
}

/* A run can cross logical action boundaries only when its geometry and
 * physical object identity remain continuous. Hard boundaries split the
 * motor segment even when the two actions point in the same direction. */
inline TaskSpanBoundaryDecision task_span_evaluate_boundary(
    const TaskSpanMotion& tail,
    const TaskSpanMotion& head,
    bool hard_boundary) {
    if (tail.kind == TaskSpanMotionKind::EXPLODE ||
        head.kind == TaskSpanMotionKind::EXPLODE) {
        return {false, false, TaskSpanBoundaryReason::TOPOLOGY_CHANGE};
    }
    if (!task_span_cells_equal(tail.player_to, head.player_from)) {
        return {false, false, TaskSpanBoundaryReason::GEOMETRY};
    }

    const TaskSpanCell tail_dir = task_span_axis_direction(
        tail.player_from, tail.player_to);
    const TaskSpanCell head_dir = task_span_axis_direction(
        head.player_from, head.player_to);
    if (!task_span_cells_equal(tail_dir, head_dir) ||
        task_span_cells_equal(tail_dir, {0, 0})) {
        return {true, false, TaskSpanBoundaryReason::DIRECTION};
    }
    if (tail.kind == TaskSpanMotionKind::PUSH &&
        head.kind == TaskSpanMotionKind::PUSH &&
        (tail.object_identity < 0 ||
         tail.object_identity != head.object_identity ||
         !task_span_cells_equal(tail.object_to, head.object_from))) {
        return {false, false, TaskSpanBoundaryReason::PHYSICAL_ENTITY};
    }
    if (hard_boundary) {
        return {true, false, TaskSpanBoundaryReason::HARD_BOUNDARY};
    }
    return {true, true, TaskSpanBoundaryReason::NONE};
}

inline bool task_span_can_continue_control_run(
    const TaskSpanMotion& tail,
    const TaskSpanMotion& head,
    bool control_stop_after_tail) {
    return task_span_evaluate_boundary(tail,
                                       head,
                                       control_stop_after_tail).physical_merge;
}

inline bool task_span_should_emit_control_frame(bool control_run_end,
                                                bool logical_task_boundary,
                                                bool later_state_change_in_run) {
    return control_run_end ||
           (logical_task_boundary && later_state_change_in_run);
}

inline TaskSpanMotionKind task_span_strongest_control_kind(
    TaskSpanMotionKind current,
    TaskSpanMotionKind candidate) {
    if (current == TaskSpanMotionKind::EXPLODE ||
        candidate == TaskSpanMotionKind::EXPLODE) {
        return TaskSpanMotionKind::EXPLODE;
    }
    if (current == TaskSpanMotionKind::PUSH ||
        candidate == TaskSpanMotionKind::PUSH) {
        return TaskSpanMotionKind::PUSH;
    }
    return TaskSpanMotionKind::MOVE;
}

inline bool task_span_should_commit_delivery(bool reaches_matching_target,
                                             bool logical_task_boundary,
                                             bool later_push_from_same_cell) {
    (void)logical_task_boundary;
    (void)later_push_from_same_cell;
    return reaches_matching_target;
}

inline bool task_span_record_boundary(TaskSpanChainStats* stats,
                                      TaskSpanBoundaryDecision decision) {
    if (!stats || !decision.append_allowed) return false;
    ++stats->task_count;
    if (decision.physical_merge) {
        ++stats->physical_merge_count;
    } else {
        ++stats->boundary_split_count;
    }
    return true;
}

inline bool task_span_cell_is_protected(TaskSpanCell cell,
                                        const TaskSpanCell* protected_cells,
                                        int protected_count) {
    if (!protected_cells || protected_count <= 0) return false;
    for (int i = 0; i < protected_count; ++i) {
        if (task_span_cells_equal(cell, protected_cells[i])) return true;
    }
    return false;
}

inline bool task_span_observation_boundary_matches(
    TaskSpanCell candidate,
    bool has_observation_endpoint,
    TaskSpanCell observation_endpoint) {
    return has_observation_endpoint &&
           task_span_cells_equal(candidate, observation_endpoint);
}

inline bool task_span_cell_is_between(TaskSpanCell from,
                                      TaskSpanCell to,
                                      TaskSpanCell cell) {
    if (from.row == to.row && cell.row == from.row) {
        const int low = from.col < to.col ? from.col : to.col;
        const int high = from.col > to.col ? from.col : to.col;
        return cell.col >= low && cell.col <= high;
    }
    if (from.col == to.col && cell.col == from.col) {
        const int low = from.row < to.row ? from.row : to.row;
        const int high = from.row > to.row ? from.row : to.row;
        return cell.row >= low && cell.row <= high;
    }
    return false;
}

inline bool task_span_segment_crosses_protected(
    TaskSpanCell from,
    TaskSpanCell to,
    const TaskSpanCell* protected_cells,
    int protected_count) {
    if (!protected_cells || protected_count <= 0) return false;
    for (int i = 0; i < protected_count; ++i) {
        if (task_span_cell_is_between(from, to, protected_cells[i])) {
            return true;
        }
    }
    return false;
}

inline const char* task_span_boundary_reason_name(
    TaskSpanBoundaryReason reason) {
    switch (reason) {
        case TaskSpanBoundaryReason::NONE: return "none";
        case TaskSpanBoundaryReason::GEOMETRY: return "geometry";
        case TaskSpanBoundaryReason::DIRECTION: return "direction";
        case TaskSpanBoundaryReason::PHYSICAL_ENTITY: return "entity";
        case TaskSpanBoundaryReason::HARD_BOUNDARY: return "hard";
        case TaskSpanBoundaryReason::TOPOLOGY_CHANGE: return "topology";
        case TaskSpanBoundaryReason::RETRY_OR_FAILURE: return "retry";
    }
    return "unknown";
}

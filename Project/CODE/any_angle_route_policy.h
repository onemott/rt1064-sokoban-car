#pragma once

#include <math.h>

/* Dependency-free policy shared by the firmware planner and host tests. */
struct AnyAngleRouteScore {
    int turns;
    int physical_segments;
    float length_cm;
    int waypoint_count;
    bool valid;
};

struct AnyAngleTurnWindow {
    int min_row;
    int max_row;
    int min_col;
    int max_col;
    int original_physical_segments;
    float original_length_cm;
};

struct AnyAngleGridPoint {
    int row;
    int col;
};

struct AnyAngleCornerRoute {
    AnyAngleGridPoint waypoints[2];
    int segment_count;
    float length_cm;
    bool valid;
};

inline int any_angle_stable_length_key(float length_cm) {
    /* A thousandth of a centimetre is below the control resolution while
     * removing sqrtf accumulation noise from equal collinear routes. */
    return (int)(length_cm * 1000.0f + 0.5f);
}

inline bool any_angle_route_score_better(const AnyAngleRouteScore& lhs,
                                         const AnyAngleRouteScore& rhs) {
    if (!lhs.valid) return false;
    if (!rhs.valid) return true;
    const int lhs_length_key = any_angle_stable_length_key(lhs.length_cm);
    const int rhs_length_key = any_angle_stable_length_key(rhs.length_cm);
    if (lhs_length_key != rhs_length_key) {
        return lhs_length_key < rhs_length_key;
    }
    if (lhs.physical_segments != rhs.physical_segments) {
        return lhs.physical_segments < rhs.physical_segments;
    }
    if (lhs.turns != rhs.turns) return lhs.turns < rhs.turns;
    return lhs.waypoint_count < rhs.waypoint_count;
}

inline bool any_angle_route_scores_equal(const AnyAngleRouteScore& lhs,
                                         const AnyAngleRouteScore& rhs) {
    return lhs.valid == rhs.valid &&
           lhs.turns == rhs.turns &&
           any_angle_stable_length_key(lhs.length_cm) ==
               any_angle_stable_length_key(rhs.length_cm) &&
           lhs.physical_segments == rhs.physical_segments &&
           lhs.waypoint_count == rhs.waypoint_count;
}

inline AnyAngleTurnWindow any_angle_make_turn_window(
    int start_row,
    int start_col,
    int terminal_row,
    int terminal_col,
    int original_physical_segments,
    float original_length_cm) {
    AnyAngleTurnWindow window;
    window.min_row = start_row < terminal_row ? start_row : terminal_row;
    window.max_row = start_row > terminal_row ? start_row : terminal_row;
    window.min_col = start_col < terminal_col ? start_col : terminal_col;
    window.max_col = start_col > terminal_col ? start_col : terminal_col;
    window.original_physical_segments = original_physical_segments;
    window.original_length_cm = original_length_cm;
    return window;
}

inline bool any_angle_point_in_turn_window(const AnyAngleTurnWindow& window,
                                           int row,
                                           int col) {
    return row >= window.min_row && row <= window.max_row &&
           col >= window.min_col && col <= window.max_col;
}

inline bool any_angle_candidate_within_original_limits(
    const AnyAngleTurnWindow& window,
    float candidate_length_cm,
    int candidate_physical_segments) {
    return candidate_physical_segments > 0 &&
           candidate_physical_segments <= window.original_physical_segments &&
           any_angle_stable_length_key(candidate_length_cm) <=
               any_angle_stable_length_key(window.original_length_cm);
}

inline bool any_angle_is_physical_45(int delta_row,
                                     int delta_col,
                                     float row_unit_cm,
                                     float col_unit_cm) {
    if (delta_row == 0 || delta_col == 0) return false;
    const float row_distance =
        (float)(delta_row < 0 ? -delta_row : delta_row) * row_unit_cm;
    const float col_distance =
        (float)(delta_col < 0 ? -delta_col : delta_col) * col_unit_cm;
    return any_angle_stable_length_key(row_distance) ==
           any_angle_stable_length_key(col_distance);
}

inline bool any_angle_same_grid_direction(int lhs_delta_row,
                                          int lhs_delta_col,
                                          int rhs_delta_row,
                                          int rhs_delta_col) {
    if ((lhs_delta_row == 0 && lhs_delta_col == 0) ||
        (rhs_delta_row == 0 && rhs_delta_col == 0)) {
        return false;
    }
    return lhs_delta_row * rhs_delta_col == lhs_delta_col * rhs_delta_row &&
           lhs_delta_row * rhs_delta_row + lhs_delta_col * rhs_delta_col > 0;
}

inline bool any_angle_candidate_respects_boundary_segment_limit(
    int candidate_physical_segments,
    int candidate_first_delta_row,
    int candidate_first_delta_col,
    int candidate_last_delta_row,
    int candidate_last_delta_col,
    int original_first_delta_row,
    int original_first_delta_col,
    int original_last_delta_row,
    int original_last_delta_col,
    bool has_incoming,
    int incoming_delta_row,
    int incoming_delta_col,
    bool has_continuation,
    int continuation_delta_row,
    int continuation_delta_col) {
    /* Preserve a complete straight prefix that already merges with PUSH;
     * any-angle may optimize only after that physical run. */
    if (has_incoming &&
        any_angle_same_grid_direction(
            incoming_delta_row, incoming_delta_col,
            original_first_delta_row, original_first_delta_col) &&
        (candidate_first_delta_row != original_first_delta_row ||
         candidate_first_delta_col != original_first_delta_col)) {
        return false;
    }
    int original_total = 2;
    int candidate_total = candidate_physical_segments;
    if (has_incoming) {
        if (!any_angle_same_grid_direction(
                incoming_delta_row, incoming_delta_col,
                original_first_delta_row, original_first_delta_col)) {
            ++original_total;
        }
        if (!any_angle_same_grid_direction(
                incoming_delta_row, incoming_delta_col,
                candidate_first_delta_row, candidate_first_delta_col)) {
            ++candidate_total;
        }
    }
    if (has_continuation) {
        if (!any_angle_same_grid_direction(
                original_last_delta_row, original_last_delta_col,
                continuation_delta_row, continuation_delta_col)) {
            ++original_total;
        }
        if (!any_angle_same_grid_direction(
                candidate_last_delta_row, candidate_last_delta_col,
                continuation_delta_row, continuation_delta_col)) {
            ++candidate_total;
        }
    }
    return candidate_physical_segments > 0 &&
           candidate_total <= original_total;
}

inline bool any_angle_candidate_respects_continuation_limit(
    int candidate_physical_segments,
    int candidate_last_delta_row,
    int candidate_last_delta_col,
    int original_last_delta_row,
    int original_last_delta_col,
    bool has_continuation,
    int continuation_delta_row,
    int continuation_delta_col) {
    return any_angle_candidate_respects_boundary_segment_limit(
        candidate_physical_segments,
        0, 0,
        candidate_last_delta_row, candidate_last_delta_col,
        0, 0,
        original_last_delta_row, original_last_delta_col,
        false, 0, 0,
        has_continuation, continuation_delta_row, continuation_delta_col);
}

inline float any_angle_grid_segment_length_cm(AnyAngleGridPoint from,
                                              AnyAngleGridPoint to,
                                              float row_unit_cm,
                                              float col_unit_cm) {
    const float row_distance = (float)(to.row - from.row) * row_unit_cm;
    const float col_distance = (float)(to.col - from.col) * col_unit_cm;
    return sqrtf(row_distance * row_distance + col_distance * col_distance);
}

inline bool any_angle_segment_enters_open_expanded_cell(
    AnyAngleGridPoint from,
    AnyAngleGridPoint to,
    AnyAngleGridPoint obstacle) {
    float t_enter = 0.0f;
    float t_exit = 1.0f;
    const float origins[2] = {(float)from.row, (float)from.col};
    const float deltas[2] = {
        (float)(to.row - from.row),
        (float)(to.col - from.col),
    };
    const float centers[2] = {(float)obstacle.row, (float)obstacle.col};
    for (int axis = 0; axis < 2; ++axis) {
        const float lower = centers[axis] - 1.0f;
        const float upper = centers[axis] + 1.0f;
        if (deltas[axis] == 0.0f) {
            if (origins[axis] <= lower || origins[axis] >= upper) return false;
            continue;
        }
        float a = (lower - origins[axis]) / deltas[axis];
        float b = (upper - origins[axis]) / deltas[axis];
        if (a > b) {
            const float tmp = a;
            a = b;
            b = tmp;
        }
        if (a > t_enter) t_enter = a;
        if (b < t_exit) t_exit = b;
        if (t_enter >= t_exit) return false;
    }
    const float lo = t_enter > 0.0f ? t_enter : 0.0f;
    const float hi = t_exit < 1.0f ? t_exit : 1.0f;
    return lo < hi;
}

template <typename SegmentClear>
inline bool any_angle_choose_bounded_corner_route(
    AnyAngleGridPoint start,
    AnyAngleGridPoint corner,
    AnyAngleGridPoint terminal,
    int rows,
    int cols,
    float row_unit_cm,
    float col_unit_cm,
    SegmentClear segment_clear,
    AnyAngleCornerRoute* out) {
    if (!out || rows <= 0 || cols <= 0) return false;
    out->valid = false;
    out->segment_count = 0;
    out->length_cm = 0.0f;

    const int first_dr = corner.row - start.row;
    const int first_dc = corner.col - start.col;
    const int second_dr = terminal.row - corner.row;
    const int second_dc = terminal.col - corner.col;
    const bool first_axis = (first_dr == 0) != (first_dc == 0);
    const bool second_axis = (second_dr == 0) != (second_dc == 0);
    const bool orthogonal = (first_dr == 0) != (second_dr == 0);
    if (!first_axis || !second_axis || !orthogonal) return false;

    const float original_length_cm =
        any_angle_grid_segment_length_cm(start, corner,
                                         row_unit_cm, col_unit_cm) +
        any_angle_grid_segment_length_cm(corner, terminal,
                                         row_unit_cm, col_unit_cm);
    const AnyAngleTurnWindow window = any_angle_make_turn_window(
        start.row, start.col, terminal.row, terminal.col,
        2, original_length_cm);

    if (segment_clear(start, terminal)) {
        out->waypoints[0] = terminal;
        out->segment_count = 1;
        out->length_cm = any_angle_grid_segment_length_cm(
            start, terminal, row_unit_cm, col_unit_cm);
        out->valid = any_angle_candidate_within_original_limits(
            window, out->length_cm, out->segment_count);
        return out->valid;
    }

    const float direct_row =
        (float)(terminal.row - start.row) * row_unit_cm;
    const float direct_col =
        (float)(terminal.col - start.col) * col_unit_cm;
    float best_deviation = 0.0f;
    float best_progress = 0.0f;
    for (int row = window.min_row; row <= window.max_row; ++row) {
        for (int col = window.min_col; col <= window.max_col; ++col) {
            if (row < 0 || row >= rows || col < 0 || col >= cols) continue;
            const AnyAngleGridPoint waypoint = {row, col};
            if ((waypoint.row == start.row && waypoint.col == start.col) ||
                (waypoint.row == terminal.row && waypoint.col == terminal.col)) {
                continue;
            }
            if (!segment_clear(start, waypoint) ||
                !segment_clear(waypoint, terminal)) {
                continue;
            }
            const float length_cm =
                any_angle_grid_segment_length_cm(start, waypoint,
                                                 row_unit_cm, col_unit_cm) +
                any_angle_grid_segment_length_cm(waypoint, terminal,
                                                 row_unit_cm, col_unit_cm);
            if (!any_angle_candidate_within_original_limits(window,
                                                            length_cm, 2)) {
                continue;
            }

            const float waypoint_row =
                (float)(waypoint.row - start.row) * row_unit_cm;
            const float waypoint_col =
                (float)(waypoint.col - start.col) * col_unit_cm;
            const float cross = direct_row * waypoint_col -
                                direct_col * waypoint_row;
            const float deviation = cross < 0.0f ? -cross : cross;
            const float progress = direct_row * waypoint_row +
                                   direct_col * waypoint_col;
            bool choose = !out->valid;
            if (!choose) {
                const int candidate_length_key =
                    any_angle_stable_length_key(length_cm);
                const int best_length_key =
                    any_angle_stable_length_key(out->length_cm);
                if (candidate_length_key != best_length_key) {
                    choose = candidate_length_key < best_length_key;
                } else if (deviation != best_deviation) {
                    choose = deviation < best_deviation;
                } else if (progress != best_progress) {
                    choose = progress > best_progress;
                } else if (waypoint.row != out->waypoints[0].row) {
                    choose = waypoint.row < out->waypoints[0].row;
                } else {
                    choose = waypoint.col < out->waypoints[0].col;
                }
            }
            if (!choose) continue;
            out->waypoints[0] = waypoint;
            out->waypoints[1] = terminal;
            out->segment_count = 2;
            out->length_cm = length_cm;
            out->valid = true;
            best_deviation = deviation;
            best_progress = progress;
        }
    }
    return out->valid;
}

/* The one-cell axial approach remains a safety proof point. It becomes a
 * physical stop only when an otherwise collinear continuation cannot prove
 * the complete chord or an earlier control boundary already forced a stop. */
inline bool any_angle_terminal_requires_restart(
    bool terminal_same_direction,
    bool complete_chord_visible,
    bool incoming_forces_new_segment) {
    return terminal_same_direction &&
           (!complete_chord_visible || incoming_forces_new_segment);
}

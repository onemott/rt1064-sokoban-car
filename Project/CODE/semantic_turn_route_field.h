#ifndef SEMANTIC_TURN_ROUTE_FIELD_H
#define SEMANTIC_TURN_ROUTE_FIELD_H

#include <stdint.h>

enum {
    SEMANTIC_TURN_FIELD_MAX_ROWS = 32,
    SEMANTIC_TURN_FIELD_MAX_COLS = 32,
    SEMANTIC_TURN_FIELD_DIRECTIONS = 4,
    SEMANTIC_TURN_FIELD_MAX_STATES =
        SEMANTIC_TURN_FIELD_MAX_ROWS *
        SEMANTIC_TURN_FIELD_MAX_COLS *
        SEMANTIC_TURN_FIELD_DIRECTIONS,
    SEMANTIC_TURN_FIELD_INF = 0x3fff
};

struct SemanticTurnRouteMetric {
    int16_t steps;
    int16_t turn_quarters;
    int8_t arrival_direction;
};

struct SemanticTurnRouteState {
    int8_t row;
    int8_t col;
    int8_t direction;
};

struct SemanticTurnRouteWorkspace {
    int16_t best_steps[SEMANTIC_TURN_FIELD_MAX_ROWS]
                      [SEMANTIC_TURN_FIELD_MAX_COLS]
                      [SEMANTIC_TURN_FIELD_DIRECTIONS];
    int16_t best_turns[SEMANTIC_TURN_FIELD_MAX_ROWS]
                      [SEMANTIC_TURN_FIELD_MAX_COLS]
                      [SEMANTIC_TURN_FIELD_DIRECTIONS];
    int16_t heap_position[SEMANTIC_TURN_FIELD_MAX_ROWS]
                         [SEMANTIC_TURN_FIELD_MAX_COLS]
                         [SEMANTIC_TURN_FIELD_DIRECTIONS];
    uint8_t closed[SEMANTIC_TURN_FIELD_MAX_ROWS]
                  [SEMANTIC_TURN_FIELD_MAX_COLS]
                  [SEMANTIC_TURN_FIELD_DIRECTIONS];
    SemanticTurnRouteState heap[SEMANTIC_TURN_FIELD_MAX_STATES];
    int heap_size;
};

inline int semantic_turn_field_quarters(int from_direction,
                                        int to_direction) {
    if (from_direction == to_direction) return 0;
    const bool opposite =
        (from_direction == 0 && to_direction == 1) ||
        (from_direction == 1 && to_direction == 0) ||
        (from_direction == 2 && to_direction == 3) ||
        (from_direction == 3 && to_direction == 2);
    return opposite ? 2 : 1;
}

inline bool semantic_turn_field_metric_better(int steps,
                                              int turns,
                                              int direction,
                                              int best_steps,
                                              int best_turns,
                                              int best_direction) {
    const int cost = steps + turns;
    const int best_cost = best_steps + best_turns;
    if (cost != best_cost) return cost < best_cost;
    if (turns != best_turns) return turns < best_turns;
    return direction < best_direction;
}

inline bool semantic_build_turn_route_field(
    int rows,
    int cols,
    const bool blocked[SEMANTIC_TURN_FIELD_MAX_ROWS]
                      [SEMANTIC_TURN_FIELD_MAX_COLS],
    int start_row,
    int start_col,
    SemanticTurnRouteWorkspace* workspace,
    SemanticTurnRouteMetric out[SEMANTIC_TURN_FIELD_MAX_ROWS]
                               [SEMANTIC_TURN_FIELD_MAX_COLS]) {
    if (!workspace || !out || rows <= 0 || cols <= 0 ||
        rows > SEMANTIC_TURN_FIELD_MAX_ROWS ||
        cols > SEMANTIC_TURN_FIELD_MAX_COLS ||
        start_row < 0 || start_row >= rows ||
        start_col < 0 || start_col >= cols ||
        blocked[start_row][start_col]) {
        return false;
    }

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            out[r][c].steps = -1;
            out[r][c].turn_quarters = -1;
            out[r][c].arrival_direction = -1;
            for (int d = 0; d < SEMANTIC_TURN_FIELD_DIRECTIONS; ++d) {
                workspace->best_steps[r][c][d] = SEMANTIC_TURN_FIELD_INF;
                workspace->best_turns[r][c][d] = SEMANTIC_TURN_FIELD_INF;
                workspace->heap_position[r][c][d] = -1;
                workspace->closed[r][c][d] = 0;
            }
        }
    }
    workspace->heap_size = 0;

    auto state_better = [&](const SemanticTurnRouteState& lhs,
                            const SemanticTurnRouteState& rhs) -> bool {
        const int lhs_steps =
            workspace->best_steps[(int)lhs.row][(int)lhs.col]
                                 [(int)lhs.direction];
        const int lhs_turns =
            workspace->best_turns[(int)lhs.row][(int)lhs.col]
                                 [(int)lhs.direction];
        const int rhs_steps =
            workspace->best_steps[(int)rhs.row][(int)rhs.col]
                                 [(int)rhs.direction];
        const int rhs_turns =
            workspace->best_turns[(int)rhs.row][(int)rhs.col]
                                 [(int)rhs.direction];
        if (lhs_steps + lhs_turns != rhs_steps + rhs_turns) {
            return lhs_steps + lhs_turns < rhs_steps + rhs_turns;
        }
        if (lhs_turns != rhs_turns) return lhs_turns < rhs_turns;
        const int lhs_order = (int)lhs.row * SEMANTIC_TURN_FIELD_MAX_COLS +
                              (int)lhs.col;
        const int rhs_order = (int)rhs.row * SEMANTIC_TURN_FIELD_MAX_COLS +
                              (int)rhs.col;
        if (lhs_order != rhs_order) return lhs_order < rhs_order;
        return lhs.direction < rhs.direction;
    };

    auto heap_swap = [&](int lhs, int rhs) {
        const SemanticTurnRouteState tmp = workspace->heap[lhs];
        workspace->heap[lhs] = workspace->heap[rhs];
        workspace->heap[rhs] = tmp;
        const SemanticTurnRouteState& left_state = workspace->heap[lhs];
        const SemanticTurnRouteState& right_state = workspace->heap[rhs];
        workspace->heap_position[(int)left_state.row][(int)left_state.col]
                                [(int)left_state.direction] = (int16_t)lhs;
        workspace->heap_position[(int)right_state.row][(int)right_state.col]
                                [(int)right_state.direction] = (int16_t)rhs;
    };

    auto heap_push_or_decrease = [&](SemanticTurnRouteState state) {
        int index = workspace->heap_position[(int)state.row][(int)state.col]
                                            [(int)state.direction];
        if (index < 0) {
            if (workspace->heap_size >= SEMANTIC_TURN_FIELD_MAX_STATES) return;
            index = workspace->heap_size++;
            workspace->heap[index] = state;
            workspace->heap_position[(int)state.row][(int)state.col]
                                    [(int)state.direction] = (int16_t)index;
        }
        while (index > 0) {
            const int parent = (index - 1) / 2;
            if (!state_better(workspace->heap[index],
                              workspace->heap[parent])) {
                break;
            }
            heap_swap(index, parent);
            index = parent;
        }
    };

    auto heap_pop = [&]() -> SemanticTurnRouteState {
        const SemanticTurnRouteState result = workspace->heap[0];
        workspace->heap_position[(int)result.row][(int)result.col]
                                [(int)result.direction] = -1;
        --workspace->heap_size;
        if (workspace->heap_size > 0) {
            workspace->heap[0] = workspace->heap[workspace->heap_size];
            const SemanticTurnRouteState& root = workspace->heap[0];
            workspace->heap_position[(int)root.row][(int)root.col]
                                    [(int)root.direction] = 0;
            int index = 0;
            while (true) {
                const int left = index * 2 + 1;
                const int right = left + 1;
                int best = index;
                if (left < workspace->heap_size &&
                    state_better(workspace->heap[left],
                                 workspace->heap[best])) {
                    best = left;
                }
                if (right < workspace->heap_size &&
                    state_better(workspace->heap[right],
                                 workspace->heap[best])) {
                    best = right;
                }
                if (best == index) break;
                heap_swap(index, best);
                index = best;
            }
        }
        return result;
    };

    const int dr[SEMANTIC_TURN_FIELD_DIRECTIONS] = {-1, 1, 0, 0};
    const int dc[SEMANTIC_TURN_FIELD_DIRECTIONS] = {0, 0, -1, 1};
    for (int d = 0; d < SEMANTIC_TURN_FIELD_DIRECTIONS; ++d) {
        const int row = start_row + dr[d];
        const int col = start_col + dc[d];
        if (row < 0 || row >= rows || col < 0 || col >= cols ||
            blocked[row][col]) {
            continue;
        }
        workspace->best_steps[row][col][d] = 1;
        workspace->best_turns[row][col][d] = 0;
        heap_push_or_decrease({(int8_t)row, (int8_t)col, (int8_t)d});
    }

    while (workspace->heap_size > 0) {
        const SemanticTurnRouteState state = heap_pop();
        const int row = state.row;
        const int col = state.col;
        const int direction = state.direction;
        if (workspace->closed[row][col][direction]) continue;
        workspace->closed[row][col][direction] = 1;
        const int steps = workspace->best_steps[row][col][direction];
        const int turns = workspace->best_turns[row][col][direction];

        for (int d = 0; d < SEMANTIC_TURN_FIELD_DIRECTIONS; ++d) {
            const int next_row = row + dr[d];
            const int next_col = col + dc[d];
            if (next_row < 0 || next_row >= rows ||
                next_col < 0 || next_col >= cols ||
                blocked[next_row][next_col]) {
                continue;
            }
            const int next_steps = steps + 1;
            const int next_turns = turns +
                semantic_turn_field_quarters(direction, d);
            if (!semantic_turn_field_metric_better(
                    next_steps,
                    next_turns,
                    d,
                    workspace->best_steps[next_row][next_col][d],
                    workspace->best_turns[next_row][next_col][d],
                    d)) {
                continue;
            }
            workspace->best_steps[next_row][next_col][d] =
                (int16_t)next_steps;
            workspace->best_turns[next_row][next_col][d] =
                (int16_t)next_turns;
            heap_push_or_decrease({(int8_t)next_row,
                                   (int8_t)next_col,
                                   (int8_t)d});
        }
    }

    out[start_row][start_col].steps = 0;
    out[start_row][start_col].turn_quarters = 0;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (r == start_row && c == start_col) continue;
            for (int d = 0; d < SEMANTIC_TURN_FIELD_DIRECTIONS; ++d) {
                const int steps = workspace->best_steps[r][c][d];
                const int turns = workspace->best_turns[r][c][d];
                if (steps >= SEMANTIC_TURN_FIELD_INF) continue;
                if (out[r][c].steps < 0 ||
                    semantic_turn_field_metric_better(
                        steps,
                        turns,
                        d,
                        out[r][c].steps,
                        out[r][c].turn_quarters,
                        out[r][c].arrival_direction)) {
                    out[r][c].steps = (int16_t)steps;
                    out[r][c].turn_quarters = (int16_t)turns;
                    out[r][c].arrival_direction = (int8_t)d;
                }
            }
        }
    }
    return true;
}

#endif

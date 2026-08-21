#pragma once

struct ClassicRouteHorizonRank {
    bool feasible;
    int incoherent_push_cells;
    int exact_distance;
    int suffix_estimate;
    int vehicle_turns;
    int box_route_penalty;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

struct ClassicProgressPrefixRank {
    bool feasible;
    int prefix_distance;
    int tail_distance;
    int vehicle_turns;
    int box_route_penalty;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

struct ClassicProgressProposalRank {
    bool feasible;
    int optimistic_total;
    int suffix_lower_bound;
    int prefix_vehicle_distance;
    int stable_box_order;
    int stable_target_order;
    int stable_endpoint_order;
};

struct ClassicCompletionRank {
    int vehicle_distance;
    int vehicle_turns;
    int box_route_penalty;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

inline bool classic_completion_rank_better(ClassicCompletionRank candidate,
                                           ClassicCompletionRank current) {
    if (candidate.vehicle_distance != current.vehicle_distance) {
        return candidate.vehicle_distance < current.vehicle_distance;
    }
    if (candidate.vehicle_turns != current.vehicle_turns) {
        return candidate.vehicle_turns < current.vehicle_turns;
    }
    if (candidate.box_route_penalty != current.box_route_penalty) {
        return candidate.box_route_penalty < current.box_route_penalty;
    }
    if (candidate.mixed_score != current.mixed_score) {
        return candidate.mixed_score < current.mixed_score;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

// Pair feasibility is established by the subtask search.  Once executable,
// the assignment objective is the car's travelled grid distance; box-shape
// penalties remain downstream tie-breakers and must not hide a shorter edge.
inline int classic_assignment_vehicle_cost(int vehicle_distance,
                                           int infinity) {
    return vehicle_distance >= 0 && vehicle_distance < infinity
         ? vehicle_distance
         : infinity;
}

// A wall-clock deadline is only a hard abort.  A partially evaluated optional
// frontier is never eligible for commit because its winner would depend on
// cache warmth or interrupt load.
inline bool classic_optional_frontier_result_usable(int evaluated_candidates,
                                                    int candidate_count,
                                                    bool frontier_proven,
                                                    bool budget_exhausted) {
    return !budget_exhausted && candidate_count >= 0 &&
           evaluated_candidates >= 0 &&
           evaluated_candidates <= candidate_count &&
           (frontier_proven || evaluated_candidates == candidate_count);
}

inline bool classic_progress_prediction_state_same(
    int candidate_box_index,
    int candidate_box_row,
    int candidate_box_col,
    int candidate_player_row,
    int candidate_player_col,
    int current_box_index,
    int current_box_row,
    int current_box_col,
    int current_player_row,
    int current_player_col) {
    return candidate_box_index == current_box_index &&
           candidate_box_row == current_box_row &&
           candidate_box_col == current_box_col &&
           candidate_player_row == current_player_row &&
           candidate_player_col == current_player_col;
}

inline bool classic_progress_suffix_bound_excludes_route(
    int travelled_distance,
    int remaining_lower_bound,
    int exclusive_upper_bound,
    int infinity) {
    if (travelled_distance < 0 || remaining_lower_bound < 0 ||
        exclusive_upper_bound >= infinity) {
        return false;
    }
    if (travelled_distance >= exclusive_upper_bound) return true;
    return remaining_lower_bound >=
           exclusive_upper_bound - travelled_distance;
}

inline int classic_progress_direction_slot(int row_delta, int col_delta) {
    if (row_delta == -1 && col_delta == 0) return 0;
    if (row_delta == 1 && col_delta == 0) return 1;
    if (row_delta == 0 && col_delta == -1) return 2;
    if (row_delta == 0 && col_delta == 1) return 3;
    return -1;
}

inline int classic_push_support_reposition_lower_bound(int previous_direction,
                                                       int next_direction) {
    if (previous_direction < 0 || previous_direction >= 4 ||
        next_direction < 0 || next_direction >= 4) {
        return 0;
    }
    if (previous_direction == next_direction) return 0;
    const bool previous_vertical = previous_direction < 2;
    const bool next_vertical = next_direction < 2;
    return previous_vertical == next_vertical ? 4 : 2;
}

struct ClassicPairingRank {
    int incoherent_push_cells;
    int box_work;
    int vehicle_distance;
    int vehicle_turns;
    int route_score;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

struct ClassicSequenceRank {
    int incoherent_push_cells;
    int box_work;
    int vehicle_distance;
    int vehicle_turns;
    int route_score;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

inline bool classic_pairing_rank_better(ClassicPairingRank candidate,
                                        ClassicPairingRank current) {
    if (candidate.vehicle_distance != current.vehicle_distance) {
        return candidate.vehicle_distance < current.vehicle_distance;
    }
    if (candidate.incoherent_push_cells != current.incoherent_push_cells) {
        return candidate.incoherent_push_cells < current.incoherent_push_cells;
    }
    if (candidate.vehicle_turns != current.vehicle_turns) {
        return candidate.vehicle_turns < current.vehicle_turns;
    }
    if (candidate.route_score != current.route_score) {
        return candidate.route_score < current.route_score;
    }
    if (candidate.mixed_score != current.mixed_score) {
        return candidate.mixed_score < current.mixed_score;
    }
    if (candidate.box_work != current.box_work) {
        return candidate.box_work < current.box_work;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

inline bool classic_sequence_rank_better(ClassicSequenceRank candidate,
                                         ClassicSequenceRank current) {
    if (candidate.vehicle_distance != current.vehicle_distance) {
        return candidate.vehicle_distance < current.vehicle_distance;
    }
    if (candidate.incoherent_push_cells != current.incoherent_push_cells) {
        return candidate.incoherent_push_cells < current.incoherent_push_cells;
    }
    if (candidate.vehicle_turns != current.vehicle_turns) {
        return candidate.vehicle_turns < current.vehicle_turns;
    }
    if (candidate.route_score != current.route_score) {
        return candidate.route_score < current.route_score;
    }
    if (candidate.mixed_score != current.mixed_score) {
        return candidate.mixed_score < current.mixed_score;
    }
    if (candidate.box_work != current.box_work) {
        return candidate.box_work < current.box_work;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

inline int classic_route_saturating_add(int lhs, int rhs, int infinity) {
    if (lhs < 0 || rhs < 0 || lhs >= infinity || rhs >= infinity ||
        lhs > infinity - rhs) {
        return infinity;
    }
    return lhs + rhs;
}

inline int classic_route_horizon_total(ClassicRouteHorizonRank rank,
                                       int infinity) {
    if (!rank.feasible) return infinity;
    return classic_route_saturating_add(rank.exact_distance,
                                        rank.suffix_estimate,
                                        infinity);
}

inline int classic_progress_prefix_total(ClassicProgressPrefixRank rank,
                                         int infinity) {
    if (!rank.feasible) return infinity;
    return classic_route_saturating_add(rank.prefix_distance,
                                        rank.tail_distance,
                                         infinity);
}

inline bool classic_progress_proposal_rank_better(
    ClassicProgressProposalRank candidate,
    ClassicProgressProposalRank current) {
    if (candidate.feasible != current.feasible) return candidate.feasible;
    if (!candidate.feasible) return false;
    if (candidate.optimistic_total != current.optimistic_total) {
        return candidate.optimistic_total < current.optimistic_total;
    }
    // At the same optimistic total, prefer the state that has already reduced
    // more unavoidable box work. The exact full-route predictor remains the
    // acceptance authority, so this only orders bounded proposal work.
    if (candidate.suffix_lower_bound != current.suffix_lower_bound) {
        return candidate.suffix_lower_bound < current.suffix_lower_bound;
    }
    if (candidate.prefix_vehicle_distance !=
        current.prefix_vehicle_distance) {
        return candidate.prefix_vehicle_distance <
               current.prefix_vehicle_distance;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    if (candidate.stable_target_order != current.stable_target_order) {
        return candidate.stable_target_order < current.stable_target_order;
    }
    return candidate.stable_endpoint_order < current.stable_endpoint_order;
}

inline bool classic_progress_complete_proposal_acceptable(
    bool baseline_complete,
    int baseline_vehicle_distance,
    int prefix_vehicle_distance,
    bool candidate_suffix_complete,
    int candidate_suffix_vehicle_distance,
    int infinity) {
    if (!candidate_suffix_complete) return false;
    const int candidate_total = classic_route_saturating_add(
        prefix_vehicle_distance, candidate_suffix_vehicle_distance, infinity);
    if (candidate_total >= infinity) return false;
    if (!baseline_complete) return true;
    return baseline_vehicle_distance >= 0 &&
           baseline_vehicle_distance < infinity &&
           candidate_total < baseline_vehicle_distance;
}

inline bool classic_verified_first_improvement_acceptable(
    bool candidate_complete,
    int candidate_total,
    bool baseline_complete,
    int baseline_vehicle_distance,
    bool baseline_bound_pruned,
    int infinity) {
    if (!candidate_complete || candidate_total < 0 ||
        candidate_total >= infinity) {
        return false;
    }
    if (baseline_complete) {
        return baseline_vehicle_distance >= 0 &&
               baseline_vehicle_distance < infinity &&
               candidate_total < baseline_vehicle_distance;
    }
    return baseline_bound_pruned;
}

inline bool classic_progress_completion_prefix_improves_vehicle_route(
    bool baseline_complete,
    int baseline_vehicle_distance,
    int prefix_vehicle_distance,
    bool candidate_suffix_complete,
    int candidate_suffix_vehicle_distance,
    int infinity) {
    if (!candidate_suffix_complete) return false;
    const int candidate_total = classic_route_saturating_add(
        prefix_vehicle_distance, candidate_suffix_vehicle_distance, infinity);
    if (candidate_total >= infinity) return false;
    if (!baseline_complete) return false;
    return baseline_vehicle_distance >= 0 &&
           baseline_vehicle_distance < infinity &&
           candidate_total < baseline_vehicle_distance;
}

// Compare a two-route exchange without subtracting costs. This is equivalent
// to "secondary extra cost < primary saving" and naturally treats a shorter
// secondary remainder as a negative marginal cost.
inline bool classic_route_marginal_exchange_improves(
    int primary_before,
    int secondary_before,
    int primary_after,
    int secondary_after,
    int secondary_transition,
    int infinity) {
    const int before = classic_route_saturating_add(
        primary_before, secondary_before, infinity);
    const int after_routes = classic_route_saturating_add(
        primary_after, secondary_after, infinity);
    const int after = classic_route_saturating_add(
        after_routes, secondary_transition, infinity);
    return before < infinity && after < before;
}

inline bool classic_progress_prefix_improves(ClassicProgressPrefixRank candidate,
                                             int baseline_total,
                                             int baseline_vehicle_turns,
                                             int infinity) {
    if (!candidate.feasible) return false;
    if (baseline_total >= infinity || baseline_vehicle_turns >= infinity) {
        return candidate.vehicle_turns < infinity &&
               classic_progress_prefix_total(candidate, infinity) < infinity;
    }
    (void)baseline_vehicle_turns;
    return classic_progress_prefix_total(candidate, infinity) < baseline_total;
}

// Compatibility form for callers that do not carry a baseline turn count.
// The Classic solver uses the full overload above; zero keeps small policy
// tests and legacy helper callers deterministic without changing their shape.
inline bool classic_progress_prefix_improves(ClassicProgressPrefixRank candidate,
                                             int baseline_total,
                                             int infinity) {
    return classic_progress_prefix_improves(candidate, baseline_total, 0,
                                             infinity);
}

inline bool classic_progress_prefix_rank_better(
    ClassicProgressPrefixRank candidate,
    ClassicProgressPrefixRank current,
    int baseline_total,
    int baseline_vehicle_turns,
    int infinity) {
    if (!classic_progress_prefix_improves(candidate,
                                          baseline_total,
                                          baseline_vehicle_turns,
                                          infinity)) {
        return false;
    }
    if (!classic_progress_prefix_improves(current,
                                          baseline_total,
                                          baseline_vehicle_turns,
                                          infinity)) {
        return true;
    }

    const int candidate_total =
        classic_progress_prefix_total(candidate, infinity);
    const int current_total =
        classic_progress_prefix_total(current, infinity);
    if (candidate_total != current_total) return candidate_total < current_total;
    if (candidate.vehicle_turns != current.vehicle_turns) {
        return candidate.vehicle_turns < current.vehicle_turns;
    }
    if (candidate.box_route_penalty != current.box_route_penalty) {
        return candidate.box_route_penalty < current.box_route_penalty;
    }
    if (candidate.mixed_score != current.mixed_score) {
        return candidate.mixed_score < current.mixed_score;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

inline bool classic_progress_complete_vehicle_route_rank_better(
    ClassicProgressPrefixRank candidate,
    ClassicProgressPrefixRank current,
    int infinity) {
    if (candidate.feasible != current.feasible) return candidate.feasible;
    if (!candidate.feasible) return false;
    const int candidate_total =
        classic_progress_prefix_total(candidate, infinity);
    const int current_total =
        classic_progress_prefix_total(current, infinity);
    if (candidate_total != current_total) return candidate_total < current_total;
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

inline bool classic_progress_prefix_rank_better(
    ClassicProgressPrefixRank candidate,
    ClassicProgressPrefixRank current,
    int baseline_total,
    int infinity) {
    return classic_progress_prefix_rank_better(candidate, current,
                                               baseline_total, 0, infinity);
}

// A progress prefix exists to change the order of useful work. If the
// simulated suffix immediately resumes the same box-to-target task, the
// complete route was already available and the prefix only adds a stop and a
// rolling-replan boundary.
inline bool classic_progress_prefix_changes_task_order(
    int staged_box_index,
    int staged_target_index,
    int suffix_first_box_index,
    int suffix_first_target_index) {
    return staged_box_index != suffix_first_box_index ||
           staged_target_index != suffix_first_target_index;
}

inline bool classic_progress_prefix_can_continue_fresh_chain(
    bool releases_blocker,
    bool uses_blocker_displacement,
    int blocker_box_index,
    int blocker_target_index,
    int staged_target_index) {
    return releases_blocker && !uses_blocker_displacement &&
           blocker_box_index >= 0 && blocker_target_index >= 0 &&
           staged_target_index >= 0;
}

inline bool classic_progress_prefix_search_needed(
    bool completing_route_found,
    bool prefix_already_used_since_completion,
    int active_tasks) {
    if (prefix_already_used_since_completion || active_tasks <= 0) {
        return false;
    }
    (void)completing_route_found;
    return true;
}

inline bool classic_progress_has_executable_baseline(
    bool joint_plan_found,
    int executable_matching_cardinality,
    int active_tasks) {
    if (joint_plan_found) return true;
    return active_tasks > 0 &&
           executable_matching_cardinality >= active_tasks;
}

inline bool classic_route_horizon_rank_better(
    ClassicRouteHorizonRank candidate,
    ClassicRouteHorizonRank current,
    int infinity) {
    if (candidate.feasible != current.feasible) return candidate.feasible;
    if (!candidate.feasible) return false;

    const int candidate_total = classic_route_horizon_total(candidate, infinity);
    const int current_total = classic_route_horizon_total(current, infinity);
    if (candidate_total != current_total) return candidate_total < current_total;
    if (candidate.incoherent_push_cells != current.incoherent_push_cells) {
        return candidate.incoherent_push_cells < current.incoherent_push_cells;
    }
    if (candidate.vehicle_turns != current.vehicle_turns) {
        return candidate.vehicle_turns < current.vehicle_turns;
    }
    if (candidate.box_route_penalty != current.box_route_penalty) {
        return candidate.box_route_penalty < current.box_route_penalty;
    }
    if (candidate.mixed_score != current.mixed_score) {
        return candidate.mixed_score < current.mixed_score;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

inline int classic_route_horizon_depth(int remaining_tasks,
                                       int exact_search_budget) {
    if (remaining_tasks <= 0 || exact_search_budget <= 0) return 0;
    return remaining_tasks < exact_search_budget
         ? remaining_tasks
         : exact_search_budget;
}

inline int classic_progress_exchange_root_horizon_depth(
    int active_tasks,
    int exact_search_budget) {
    if (active_tasks <= 0 || exact_search_budget <= 0) return 0;
    return active_tasks <= exact_search_budget ? active_tasks : 1;
}

inline int classic_route_suffix_horizon_depth(int root_depth,
                                              int completed_tasks) {
    if (root_depth <= 0 || completed_tasks >= root_depth) return 0;
    if (completed_tasks <= 0) return root_depth;
    return root_depth - completed_tasks;
}

inline bool classic_route_suffix_horizon_is_exact(int remaining_tasks,
                                                  int suffix_depth) {
    return remaining_tasks <= 0 ||
           (suffix_depth > 0 && remaining_tasks <= suffix_depth);
}

inline bool classic_route_horizon_enabled(int remaining_tasks,
                                          int exact_search_budget) {
    return exact_search_budget > 0 &&
           remaining_tasks > exact_search_budget;
}

inline int classic_route_abs(int value) {
    return value < 0 ? -value : value;
}

inline bool classic_safe_prefix_preserves_target_progress(
    int committed_box_index,
    int committed_target_index,
    int candidate_box_index,
    int candidate_target_index,
    int box_row,
    int box_col,
    int next_row,
    int next_col,
    int target_row,
    int target_col) {
    (void)committed_box_index;
    (void)committed_target_index;
    (void)candidate_box_index;
    (void)candidate_target_index;
    const int before = classic_route_abs(box_row - target_row) +
                       classic_route_abs(box_col - target_col);
    const int after = classic_route_abs(next_row - target_row) +
                      classic_route_abs(next_col - target_col);
    return after < before;
}

inline bool classic_safe_prefix_target_switch_keeps_direction(
    int committed_box_index,
    int committed_target_index,
    int candidate_box_index,
    int candidate_target_index,
    int previous_row_delta,
    int previous_col_delta,
    int candidate_row_delta,
    int candidate_col_delta) {
    if (committed_box_index != candidate_box_index ||
        committed_target_index < 0 ||
        committed_target_index == candidate_target_index) {
        return true;
    }
    return previous_row_delta == candidate_row_delta &&
           previous_col_delta == candidate_col_delta &&
           classic_route_abs(candidate_row_delta) +
           classic_route_abs(candidate_col_delta) == 1;
}

inline bool classic_safe_prefix_stops_before_target(
    int player_row,
    int player_col,
    int box_row,
    int box_col,
    int target_row,
    int target_col) {
    const int push_row = box_row - player_row;
    const int push_col = box_col - player_col;
    return classic_route_abs(push_row) + classic_route_abs(push_col) == 1 &&
           target_row == box_row + push_row &&
           target_col == box_col + push_col;
}

inline bool classic_deferred_safe_prefix_can_append(
    int pending_box_index,
    int candidate_box_index,
    int pending_row_delta,
    int pending_col_delta,
    int candidate_row_delta,
    int candidate_col_delta,
    bool candidate_starts_at_pending_player,
    bool candidate_contains_only_pushes,
    bool candidate_reaches_target) {
    (void)candidate_reaches_target;
    return pending_box_index >= 0 &&
           pending_box_index == candidate_box_index &&
           candidate_starts_at_pending_player &&
           candidate_contains_only_pushes &&
           pending_row_delta == candidate_row_delta &&
           pending_col_delta == candidate_col_delta &&
           classic_route_abs(candidate_row_delta) +
               classic_route_abs(candidate_col_delta) == 1;
}

inline bool classic_opportunistic_completion_geometry(
    int primary_box_index,
    int candidate_box_index,
    int player_row,
    int player_col,
    int box_row,
    int box_col,
    int target_row,
    int target_col,
    bool target_available,
    bool destination_clear) {
    if (primary_box_index == candidate_box_index ||
        candidate_box_index < 0 || !target_available || !destination_clear) {
        return false;
    }
    const int push_row = box_row - player_row;
    const int push_col = box_col - player_col;
    if (classic_route_abs(push_row) + classic_route_abs(push_col) != 1) {
        return false;
    }
    return target_row == box_row + push_row &&
           target_col == box_col + push_col;
}

inline int classic_box_route_step_penalty(
    int box_row,
    int box_col,
    int next_row,
    int next_col,
    int target_row,
    int target_col,
    int last_push_dir,
    int next_push_dir,
    int away_penalty,
    int target_cross_penalty,
    int direction_change_penalty,
    int reverse_penalty) {
    int penalty = 0;
    const int before_distance =
        classic_route_abs(box_row - target_row) +
        classic_route_abs(box_col - target_col);
    const int after_distance =
        classic_route_abs(next_row - target_row) +
        classic_route_abs(next_col - target_col);
    if (after_distance > before_distance) penalty += away_penalty;

    if ((box_row == target_row && next_row != target_row) ||
        (box_col == target_col && next_col != target_col) ||
        ((box_row - target_row) * (next_row - target_row) < 0) ||
        ((box_col - target_col) * (next_col - target_col) < 0)) {
        penalty += target_cross_penalty;
    }

    if (last_push_dir >= 0 && next_push_dir >= 0 &&
        last_push_dir != next_push_dir) {
        penalty += direction_change_penalty;
        if (next_push_dir == (last_push_dir ^ 1)) {
            penalty += reverse_penalty;
        }
    }
    return penalty;
}

inline bool classic_box_route_step_is_coherent(
    int box_row,
    int box_col,
    int next_row,
    int next_col,
    int target_row,
    int target_col) {
    const int before_distance =
        classic_route_abs(box_row - target_row) +
        classic_route_abs(box_col - target_col);
    const int after_distance =
        classic_route_abs(next_row - target_row) +
        classic_route_abs(next_col - target_col);
    if (after_distance > before_distance) return false;

    return !((box_row == target_row && next_row != target_row) ||
             (box_col == target_col && next_col != target_col) ||
             ((box_row - target_row) * (next_row - target_row) < 0) ||
             ((box_col - target_col) * (next_col - target_col) < 0));
}

// Compare a concrete box route with the wall-only reverse-push lower bound.
// Unlike Manhattan monotonicity, this does not penalize a detour that is
// physically required to get around a wall or obtain pushing support.
inline int classic_route_push_excess(int actual_push_cells,
                                     int static_push_distance,
                                     int infinity) {
    if (actual_push_cells < 0 || actual_push_cells >= infinity ||
        static_push_distance < 0 || static_push_distance >= infinity) {
        return 0;
    }
    return actual_push_cells > static_push_distance
         ? actual_push_cells - static_push_distance
         : 0;
}

inline bool classic_relaxed_assignment_edge_requires_expansion(
    bool route_materialized,
    int push_excess_cells) {
    return !route_materialized || push_excess_cells > 0;
}

// Encode a lexicographic assignment objective without a tuned weight.  One
// unit of primary cost dominates the largest possible secondary sum across
// every assignment row.
inline int classic_lexicographic_assignment_cost(int primary,
                                                 int secondary,
                                                 int row_count,
                                                 int max_secondary,
                                                 int infinity) {
    if (primary < 0 || secondary < 0 || row_count <= 0 ||
        max_secondary < 0 || primary >= infinity || secondary >= infinity) {
        return infinity;
    }
    const long long dominance =
        (long long)row_count * (long long)max_secondary + 1LL;
    const long long encoded =
        (long long)primary * dominance + (long long)secondary;
    return encoded < infinity ? (int)encoded : infinity;
}

inline bool classic_build_static_push_distances(
    const unsigned char* walls,
    int rows,
    int cols,
    int target_row,
    int target_col,
    int infinity,
    int* distances,
    int* queue_cells,
    int capacity) {
    if (!walls || !distances || !queue_cells || rows <= 0 || cols <= 0 ||
        rows > capacity / cols || target_row < 0 || target_row >= rows ||
        target_col < 0 || target_col >= cols ||
        walls[target_row * cols + target_col]) {
        return false;
    }

    const int cell_count = rows * cols;
    for (int i = 0; i < cell_count; ++i) distances[i] = infinity;

    const int target_cell = target_row * cols + target_col;
    distances[target_cell] = 0;
    int head = 0;
    int tail = 0;
    queue_cells[tail++] = target_cell;
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    while (head < tail) {
        const int current = queue_cells[head++];
        const int current_row = current / cols;
        const int current_col = current % cols;
        for (int d = 0; d < 4; ++d) {
            const int predecessor_row = current_row - dr[d];
            const int predecessor_col = current_col - dc[d];
            const int support_row = predecessor_row - dr[d];
            const int support_col = predecessor_col - dc[d];
            if (predecessor_row < 0 || predecessor_row >= rows ||
                predecessor_col < 0 || predecessor_col >= cols ||
                support_row < 0 || support_row >= rows ||
                support_col < 0 || support_col >= cols) {
                continue;
            }
            const int predecessor = predecessor_row * cols + predecessor_col;
            const int support = support_row * cols + support_col;
            if (walls[predecessor] || walls[support] ||
                distances[predecessor] < infinity) {
                continue;
            }
            distances[predecessor] = distances[current] + 1;
            if (tail >= capacity) return false;
            queue_cells[tail++] = predecessor;
        }
    }
    return true;
}

inline bool classic_relaxed_assignment_is_usable(
    int current_matching,
    int required_matching,
    int relaxed_matching,
    int currently_executable_relaxed_edges) {
    return required_matching > 0 && current_matching < required_matching &&
           relaxed_matching == required_matching &&
           currently_executable_relaxed_edges > 0;
}

inline int classic_vehicle_direction_index(int delta_row, int delta_col) {
    const int row_sign = (delta_row > 0) - (delta_row < 0);
    const int col_sign = (delta_col > 0) - (delta_col < 0);
    if (row_sign == 0 && col_sign == 0) return -1;
    return (row_sign + 1) * 3 + (col_sign + 1);
}

inline int classic_min_remaining_box_turns(int box_row,
                                           int box_col,
                                           int target_row,
                                           int target_col,
                                           int last_push_dir) {
    int required_dirs[2];
    int required_count = 0;
    if (box_row != target_row) {
        required_dirs[required_count++] = box_row < target_row ? 1 : 0;
    }
    if (box_col != target_col) {
        required_dirs[required_count++] = box_col < target_col ? 3 : 2;
    }
    if (required_count == 0) return 0;
    if (required_count == 1) {
        return last_push_dir >= 0 && last_push_dir != required_dirs[0] ? 1 : 0;
    }
    if (last_push_dir < 0 || last_push_dir == required_dirs[0] ||
        last_push_dir == required_dirs[1]) {
        return 1;
    }
    return 2;
}

/* A monotone three-segment rewrite may turn on an intermediate row/column,
 * but it must not cross the target coordinate and then reverse that axis.
 * Such an overshoot is a detour, not a monotone route. */
inline bool classic_route_pivot_on_target_interval(int start,
                                                   int target,
                                                   int pivot) {
    const int low = start < target ? start : target;
    const int high = start > target ? start : target;
    return pivot >= low && pivot <= high;
}

// A staged box can become turnable after another box leaves the support cell
// behind its next target-reducing push. The staged move itself must be a
// straight push run; reachability and full-route benefit are checked by the
// caller against the current planning state.
inline bool classic_progress_blocker_staging_geometry(
    int box_row,
    int box_col,
    int target_row,
    int target_col,
    int blocker_row,
    int blocker_col,
    int next_dir_row,
    int next_dir_col) {
    if (classic_route_abs(next_dir_row) + classic_route_abs(next_dir_col) != 1) {
        return false;
    }

    const int staging_row = blocker_row + next_dir_row;
    const int staging_col = blocker_col + next_dir_col;
    if ((staging_row == box_row && staging_col == box_col) ||
        (staging_row != box_row && staging_col != box_col)) {
        return false;
    }

    const int before = classic_route_abs(target_row - staging_row) +
                       classic_route_abs(target_col - staging_col);
    const int after = classic_route_abs(target_row -
                                        (staging_row + next_dir_row)) +
                      classic_route_abs(target_col -
                                        (staging_col + next_dir_col));
    return after < before;
}

inline bool classic_progress_staging_next_push_is_usable(
    bool destination_in_bounds,
    bool destination_is_wall,
    bool destination_is_occupied,
    bool destination_is_dead_end,
    bool destination_is_target) {
    return destination_in_bounds &&
           !destination_is_wall &&
           !destination_is_occupied &&
           (!destination_is_dead_end || destination_is_target);
}

inline bool classic_opportunistic_target_is_reserved_for_other_box(
    int candidate_box_index,
    int candidate_target_index,
    int reserved_target_a,
    int reserved_owner_a,
    int reserved_target_b,
    int reserved_owner_b) {
    return (candidate_target_index == reserved_target_a &&
            candidate_box_index != reserved_owner_a) ||
           (candidate_target_index == reserved_target_b &&
            candidate_box_index != reserved_owner_b);
}

struct ClassicOpportunisticCompletionRank {
    bool feasible;
    int remaining_assignment_cost;
    int stable_box_order;
    int stable_target_order;
};

inline bool classic_opportunistic_completion_rank_better(
    ClassicOpportunisticCompletionRank candidate,
    ClassicOpportunisticCompletionRank current) {
    if (candidate.feasible != current.feasible) return candidate.feasible;
    if (!candidate.feasible) return false;
    if (candidate.remaining_assignment_cost !=
        current.remaining_assignment_cost) {
        return candidate.remaining_assignment_cost <
               current.remaining_assignment_cost;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
}

inline bool classic_bomb_completion_prefix_strictly_shortens_vehicle_route(
    bool baseline_complete,
    int baseline_vehicle_distance,
    bool candidate_complete,
    int candidate_vehicle_distance,
    int infinity) {
    return baseline_complete && candidate_complete &&
           baseline_vehicle_distance >= 0 &&
           baseline_vehicle_distance < infinity &&
           candidate_vehicle_distance >= 0 &&
           candidate_vehicle_distance < baseline_vehicle_distance;
}

inline int classic_route_candidate_limit(int candidate_count,
                                         int exact_search_budget) {
    if (candidate_count <= 0 || exact_search_budget <= 0) return 0;
    // A bounded horizon is a uniform time budget.  Widening the root frontier
    // as the task table grows multiplies full subtask searches and turns the
    // budget into a map-size-dependent cost.  The collector already orders
    // zero-approach opportunities first, so the fixed prefix retains those
    // physically actionable alternatives without opening an unbounded width.
    return candidate_count < exact_search_budget
         ? candidate_count
         : exact_search_budget;
}

struct ClassicBoundedCandidatePair {
    int row;
    int target;
    bool zero_approach;
};

inline int classic_collect_bounded_candidate_frontier(
    const int* cost,
    int box_count,
    int target_count,
    int stride,
    int infinity,
    const int* assignment,
    const int* stable_box_order,
    const int* stable_target_order,
    const bool* zero_approach_edges,
    ClassicBoundedCandidatePair* candidates,
    int capacity) {
    if (cost == 0 || assignment == 0 || candidates == 0 ||
        box_count <= 0 || target_count <= 0 ||
        stride < box_count || stride < target_count || capacity <= 0) {
        return 0;
    }

    int count = 0;
    const auto stable_box = [&](int row) {
        return stable_box_order ? stable_box_order[row] : row;
    };
    const auto stable_target = [&](int target) {
        return stable_target_order ? stable_target_order[target] : target;
    };
    const auto better = [&](const ClassicBoundedCandidatePair& candidate,
                            const ClassicBoundedCandidatePair& current) {
        if (candidate.zero_approach != current.zero_approach) {
            return candidate.zero_approach;
        }
        const int candidate_cost =
            cost[candidate.row * stride + candidate.target];
        const int current_cost = cost[current.row * stride + current.target];
        if (candidate_cost != current_cost) {
            return candidate_cost < current_cost;
        }
        const int candidate_box = stable_box(candidate.row);
        const int current_box = stable_box(current.row);
        if (candidate_box != current_box) return candidate_box < current_box;
        return stable_target(candidate.target) < stable_target(current.target);
    };
    const auto insert = [&](int row, int target, bool zero_approach) {
        if (row < 0 || row >= box_count ||
            target < 0 || target >= target_count ||
            cost[row * stride + target] >= infinity) {
            return;
        }
        for (int i = 0; i < count; ++i) {
            if (candidates[i].row == row && candidates[i].target == target) {
                return;
            }
        }

        const ClassicBoundedCandidatePair candidate = {
            row, target, zero_approach
        };
        int position = count;
        while (position > 0 && better(candidate, candidates[position - 1])) {
            --position;
        }
        if (position >= capacity) return;
        const int last = count < capacity ? count : capacity - 1;
        for (int i = last; i > position; --i) {
            candidates[i] = candidates[i - 1];
        }
        candidates[position] = candidate;
        if (count < capacity) ++count;
    };

    for (int row = 0; row < box_count; ++row) {
        const int target = assignment[row];
        const bool zero_approach =
            target >= 0 && target < target_count && zero_approach_edges &&
            zero_approach_edges[row * stride + target];
        insert(row, target, zero_approach);
    }
    if (zero_approach_edges) {
        for (int row = 0; row < box_count; ++row) {
            for (int target = 0; target < target_count; ++target) {
                if (zero_approach_edges[row * stride + target]) {
                    insert(row, target, true);
                }
            }
        }
    }
    return count;
}

enum { CLASSIC_ROUTE_MATCHING_MAX_TASKS = 16 };

inline bool classic_route_augment_finite_match(
    int row,
    const int* cost,
    int row_count,
    int target_count,
    int stride,
    int infinity,
    bool* seen_targets,
    int* target_to_row) {
    if (row < 0 || row >= row_count || cost == 0 ||
        seen_targets == 0 || target_to_row == 0) {
        return false;
    }
    for (int target = 0; target < target_count; ++target) {
        if (cost[row * stride + target] >= infinity ||
            seen_targets[target]) {
            continue;
        }
        seen_targets[target] = true;
        if (target_to_row[target] < 0 ||
            classic_route_augment_finite_match(
                target_to_row[target], cost, row_count, target_count,
                stride, infinity, seen_targets, target_to_row)) {
            target_to_row[target] = row;
            return true;
        }
    }
    return false;
}

// Counts the largest set of simultaneously executable box-target pairs.
// Unlike Hungarian total cost, this remains meaningful when no perfect
// assignment exists because serial target consumption may expose more pairs.
inline int classic_route_matching_cardinality(
    const int* cost,
    int row_count,
    int target_count,
    int stride,
    int infinity) {
    if (cost == 0 || row_count < 0 || target_count < 0 ||
        row_count > CLASSIC_ROUTE_MATCHING_MAX_TASKS ||
        target_count > CLASSIC_ROUTE_MATCHING_MAX_TASKS ||
        stride < target_count) {
        return 0;
    }

    int target_to_row[CLASSIC_ROUTE_MATCHING_MAX_TASKS];
    for (int target = 0; target < target_count; ++target) {
        target_to_row[target] = -1;
    }

    int matched = 0;
    for (int row = 0; row < row_count; ++row) {
        bool seen_targets[CLASSIC_ROUTE_MATCHING_MAX_TASKS] = {};
        if (classic_route_augment_finite_match(
                row, cost, row_count, target_count, stride, infinity,
                seen_targets, target_to_row)) {
            ++matched;
        }
    }
    return matched;
}

// A real completion removes one box. It is monotone serial progress only when
// the remaining state retains every matching slot that can still exist.
inline bool classic_serial_completion_preserves_frontier(
    int matching_before,
    int matching_after,
    int remaining_tasks) {
    if (matching_before < 0 || matching_after < 0 || remaining_tasks < 0 ||
        matching_after > remaining_tasks) {
        return false;
    }
    const int required_after = matching_before < remaining_tasks
                             ? matching_before : remaining_tasks;
    return matching_after >= required_after;
}

enum {
    // Serial-frontier probes per remainder-table size: every legal input with
    // the same task dimensions receives the same coverage in each round.
    CLASSIC_SERIAL_FRONTIER_PROBE_MATRICES = 2,
    // Hard cap so the largest supported task table still bounds the work.
    CLASSIC_SERIAL_FRONTIER_PROBE_LIMIT = 512
};

// Uniform, input-agnostic budget of raw-cost probes for serial-frontier
// restoration. It is derived only from the current task-table dimensions and
// shared by every candidate of one planning round; exhaustion conservatively
// rejects the restoration instead of committing an unproven box state.
inline int classic_serial_frontier_probe_budget(int row_count,
                                                int col_count) {
    if (row_count <= 0 || col_count <= 0) return 0;
    long long pairs = (long long)row_count * (long long)col_count;
    long long budget = pairs * CLASSIC_SERIAL_FRONTIER_PROBE_MATRICES;
    if (budget > CLASSIC_SERIAL_FRONTIER_PROBE_LIMIT) {
        budget = CLASSIC_SERIAL_FRONTIER_PROBE_LIMIT;
    }
    return (int)budget;
}

// Preserve enough probes for every later candidate to inspect at least one
// target row. The leading candidate may still consume a complete remainder
// matrix when the round budget permits it.
inline int classic_serial_candidate_probe_quota(int remaining_budget,
                                                int candidate_work,
                                                int candidates_remaining,
                                                int minimum_probe_slice) {
    if (remaining_budget <= 0 || candidate_work <= 0 ||
        candidates_remaining <= 0 || minimum_probe_slice <= 0) {
        return 0;
    }
    const long long later_reserve =
        (long long)(candidates_remaining - 1) * minimum_probe_slice;
    int quota = remaining_budget;
    if ((long long)remaining_budget > later_reserve) {
        quota = (int)((long long)remaining_budget - later_reserve);
    } else if (quota > minimum_probe_slice) {
        quota = minimum_probe_slice;
    }
    if (quota > candidate_work) quota = candidate_work;
    return quota;
}

inline bool classic_serial_probe_proof_complete(int probes_used,
                                                int candidate_work,
                                                int matching_found,
                                                int matching_required) {
    if (probes_used < 0 || candidate_work < 0 || matching_found < 0 ||
        matching_required < 0 || probes_used > candidate_work) {
        return false;
    }
    return matching_found >= matching_required ||
           probes_used == candidate_work;
}

// A failed dynamic search is stronger evidence than static matching. Even a
// perfect Hungarian assignment can contain only bad first moves, so its
// finite non-assigned edges remain eligible for bounded recovery.
inline bool classic_should_expand_alternative_frontier(
    bool joint_plan_found,
    int executable_matching,
    int active_tasks) {
    return !joint_plan_found && active_tasks > 0 &&
           executable_matching >= 0 && executable_matching <= active_tasks;
}

enum {
    CLASSIC_ROUTE_ALTERNATIVE_FRONTIER_CAPACITY =
        2 * CLASSIC_ROUTE_MATCHING_MAX_TASKS
};

struct ClassicFrontierAlternative {
    int row;
    int target;
    int cost;
};

inline bool classic_frontier_alternative_better(
    const ClassicFrontierAlternative& candidate,
    const ClassicFrontierAlternative& current,
    const int* row_order,
    const int* target_order) {
    if (candidate.cost != current.cost) return candidate.cost < current.cost;
    if (row_order[candidate.row] != row_order[current.row]) {
        return row_order[candidate.row] < row_order[current.row];
    }
    return target_order[candidate.target] < target_order[current.target];
}

// A bounded recovery frontier must not let several cheap alternatives from one
// box hide every alternative of another box. Keep the best non-assigned edge
// for each live box and each free target, deduplicate, then restore the normal
// stable cost order. The maximum is 2 * task count, independent of exact-search
// depth and far smaller than scanning the complete task matrix.
inline int classic_collect_alternative_frontier(
    const int* cost,
    int row_count,
    int target_count,
    int stride,
    int infinity,
    const int* assignment,
    const int* row_order,
    const int* target_order,
    ClassicFrontierAlternative* output,
    int output_capacity) {
    if (cost == 0 || assignment == 0 || row_order == 0 ||
        target_order == 0 || output == 0 || row_count <= 0 ||
        target_count <= 0 || stride < target_count || output_capacity <= 0 ||
        row_count > CLASSIC_ROUTE_MATCHING_MAX_TASKS ||
        target_count > CLASSIC_ROUTE_MATCHING_MAX_TASKS) {
        return 0;
    }

    int count = 0;
    auto insert_unique = [&](ClassicFrontierAlternative candidate) {
        for (int i = 0; i < count; ++i) {
            if (output[i].row == candidate.row &&
                output[i].target == candidate.target) {
                return;
            }
        }

        int pos = count;
        while (pos > 0 && classic_frontier_alternative_better(
                              candidate, output[pos - 1],
                              row_order, target_order)) {
            --pos;
        }
        if (pos >= output_capacity) return;

        int shift_from = count < output_capacity
                       ? count : output_capacity - 1;
        for (int i = shift_from; i > pos; --i) {
            output[i] = output[i - 1];
        }
        output[pos] = candidate;
        if (count < output_capacity) ++count;
    };

    for (int row = 0; row < row_count; ++row) {
        ClassicFrontierAlternative best = {-1, -1, infinity};
        for (int target = 0; target < target_count; ++target) {
            const int edge_cost = cost[row * stride + target];
            if (edge_cost >= infinity || assignment[row] == target) continue;
            ClassicFrontierAlternative candidate = {row, target, edge_cost};
            if (best.row < 0 || classic_frontier_alternative_better(
                                    candidate, best, row_order, target_order)) {
                best = candidate;
            }
        }
        if (best.row >= 0) insert_unique(best);
    }

    for (int target = 0; target < target_count; ++target) {
        ClassicFrontierAlternative best = {-1, -1, infinity};
        for (int row = 0; row < row_count; ++row) {
            const int edge_cost = cost[row * stride + target];
            if (edge_cost >= infinity || assignment[row] == target) continue;
            ClassicFrontierAlternative candidate = {row, target, edge_cost};
            if (best.row < 0 || classic_frontier_alternative_better(
                                    candidate, best, row_order, target_order)) {
                best = candidate;
            }
        }
        if (best.row >= 0) insert_unique(best);
    }
    return count;
}

// Keep the bounded frontier on the normal path. A complete finite-edge scan is
// reserved for the rare case where every bounded candidate failed to produce
// either a completion, a safe prefix, or a proven bomb-rescuable successor.
inline bool classic_should_scan_full_finite_fallback(
    bool joint_plan_found,
    int bounded_candidate_count,
    bool bounded_completion_found,
    bool safe_prefix_found,
    bool bomb_rescue_found) {
    return !joint_plan_found && bounded_candidate_count > 0 &&
           !bounded_completion_found && !safe_prefix_found &&
           !bomb_rescue_found;
}

inline bool classic_safe_prefix_survives_cycle_check(
    bool safe_prefix_found,
    bool transition_is_novel) {
    return safe_prefix_found && transition_is_novel;
}

inline bool classic_round_budget_exhausted(int active_tasks,
                                            int completed_rounds,
                                            int round_limit) {
    return active_tasks > 0 && completed_rounds > round_limit;
}

enum {
    // Consecutive repeated planning states. Novel staging is handled by a
    // separate state history and does not consume this shorter cycle budget.
    CLASSIC_ROUTE_STALL_ROUND_BASE = 48,
    CLASSIC_ROUTE_STALL_ROUNDS_PER_TASK = 16,
    CLASSIC_ROUTE_STALL_ROUND_LIMIT = 4096,
    CLASSIC_ROUTE_TOTAL_ROUND_MULTIPLIER = 4,
    CLASSIC_ROUTE_TOTAL_ROUND_LIMIT = 4096
};

// Uniform repeated-state bound for the greedy round loop.
inline int classic_route_stall_round_limit(int task_count) {
    long long limit = CLASSIC_ROUTE_STALL_ROUND_BASE;
    if (task_count > 0) {
        limit += (long long)CLASSIC_ROUTE_STALL_ROUNDS_PER_TASK * task_count;
    }
    if (limit > CLASSIC_ROUTE_STALL_ROUND_LIMIT) {
        limit = CLASSIC_ROUTE_STALL_ROUND_LIMIT;
    }
    return (int)limit;
}

// Novel staging configurations are real search progress, but the solver still
// needs a separate uniform work ceiling for adversarial inputs. Exhausting this
// budget is a resource result, not proof that the puzzle is unsolvable.
inline int classic_route_total_round_limit(int task_count) {
    long long limit =
        (long long)classic_route_stall_round_limit(task_count) *
        CLASSIC_ROUTE_TOTAL_ROUND_MULTIPLIER;
    if (limit > CLASSIC_ROUTE_TOTAL_ROUND_LIMIT) {
        limit = CLASSIC_ROUTE_TOTAL_ROUND_LIMIT;
    }
    return (int)limit;
}

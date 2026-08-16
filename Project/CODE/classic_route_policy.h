#pragma once

struct ClassicRouteHorizonRank {
    bool feasible;
    int exact_distance;
    int suffix_estimate;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

struct ClassicProgressPrefixRank {
    bool feasible;
    int prefix_distance;
    int tail_distance;
    int mixed_score;
    int stable_box_order;
    int stable_target_order;
};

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
                                             int infinity) {
    if (!candidate.feasible) return false;
    if (baseline_total >= infinity) {
        return classic_progress_prefix_total(candidate, infinity) < infinity;
    }
    return classic_route_marginal_exchange_improves(
        baseline_total,
        0,
        candidate.prefix_distance,
        candidate.tail_distance,
        0,
        infinity);
}

inline bool classic_progress_prefix_rank_better(
    ClassicProgressPrefixRank candidate,
    ClassicProgressPrefixRank current,
    int baseline_total,
    int infinity) {
    if (!classic_progress_prefix_improves(candidate,
                                          baseline_total,
                                          infinity)) {
        return false;
    }
    if (!classic_progress_prefix_improves(current,
                                          baseline_total,
                                          infinity)) {
        return true;
    }

    const int candidate_total =
        classic_progress_prefix_total(candidate, infinity);
    const int current_total =
        classic_progress_prefix_total(current, infinity);
    if (candidate_total != current_total) return candidate_total < current_total;
    if (candidate.mixed_score != current.mixed_score) {
        return candidate.mixed_score < current.mixed_score;
    }
    if (candidate.stable_box_order != current.stable_box_order) {
        return candidate.stable_box_order < current.stable_box_order;
    }
    return candidate.stable_target_order < current.stable_target_order;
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

inline int classic_route_candidate_limit(int candidate_count,
                                         int exact_search_budget) {
    if (candidate_count <= 0 || exact_search_budget <= 0) return 0;
    if (candidate_count <= exact_search_budget) return candidate_count;
    const int large_task_boundary = 2 * exact_search_budget;
    return candidate_count > large_task_boundary
         ? exact_search_budget + candidate_count - large_task_boundary
         : exact_search_budget;
}

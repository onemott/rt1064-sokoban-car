#pragma once

#include <stdint.h>

enum class SolverSearchTermination : uint8_t {
    SOLVED = 0,
    UNREACHABLE,
    RESOURCE_EXHAUSTED
};

struct SolverCostResult {
    int cost;
    SolverSearchTermination termination;
};

inline SolverCostResult solver_cost_result(int cost,
                                           bool route_found,
                                           bool resource_exhausted,
                                           int infinity) {
    SolverCostResult result = {cost, SolverSearchTermination::UNREACHABLE};
    if (route_found && cost < infinity) {
        result.termination = SolverSearchTermination::SOLVED;
    } else if (resource_exhausted) {
        result.cost = infinity;
        result.termination = SolverSearchTermination::RESOURCE_EXHAUSTED;
    } else {
        result.cost = infinity;
    }
    return result;
}

inline bool solver_map_shape_supported(int rows,
                                       int cols,
                                       int max_rows,
                                       int max_cols) {
    return rows > 0 && cols > 0 && rows <= max_rows && cols <= max_cols;
}

inline SolverSearchTermination solver_search_termination(
    bool goal_found,
    bool resource_exhausted) {
    if (goal_found) return SolverSearchTermination::SOLVED;
    return resource_exhausted
         ? SolverSearchTermination::RESOURCE_EXHAUSTED
         : SolverSearchTermination::UNREACHABLE;
}

inline bool solver_merge_failed_search_exhaustion(
    bool selected_result_success,
    bool first_attempt_exhausted,
    bool second_attempt_exhausted) {
    return !selected_result_success &&
           (first_attempt_exhausted || second_attempt_exhausted);
}

inline SolverSearchTermination solver_matching_termination(
    int executable_matching,
    int required_matching,
    bool any_pair_resource_exhausted) {
    if (required_matching <= 0 || executable_matching >= required_matching) {
        return SolverSearchTermination::SOLVED;
    }
    return any_pair_resource_exhausted
         ? SolverSearchTermination::RESOURCE_EXHAUSTED
         : SolverSearchTermination::UNREACHABLE;
}

inline bool solver_edge_is_hard_unreachable(
    SolverSearchTermination termination) {
    return termination == SolverSearchTermination::UNREACHABLE;
}

inline bool solver_two_requirements_have_distinct_resources(
    uint32_t first_mask,
    uint32_t second_mask) {
    for (int first = 0; first < 32; ++first) {
        const uint32_t first_bit = (uint32_t)1u << first;
        if ((first_mask & first_bit) == 0u) continue;
        if ((second_mask & ~first_bit) != 0u) return true;
    }
    return false;
}

struct ClassicTransitionKey {
    uint64_t state_signature;
    int object_identity;
    int from_row;
    int from_col;
    int to_row;
    int to_col;
};

class ClassicPlanningStateHistory {
public:
    enum { CAPACITY = 512 };

    ClassicPlanningStateHistory() : count_(0), next_(0) {}

    void clear() {
        count_ = 0;
        next_ = 0;
    }

    bool remember(uint64_t signature) {
        for (int i = 0; i < count_; ++i) {
            if (entries_[i] == signature) return false;
        }
        if (count_ < CAPACITY) {
            entries_[count_++] = signature;
            return true;
        }
        entries_[next_] = signature;
        next_ = (next_ + 1) % CAPACITY;
        return true;
    }

private:
    uint64_t entries_[CAPACITY];
    int count_;
    int next_;
};

inline bool classic_transition_keys_equal(const ClassicTransitionKey& lhs,
                                          const ClassicTransitionKey& rhs) {
    return lhs.state_signature == rhs.state_signature &&
           lhs.object_identity == rhs.object_identity &&
           lhs.from_row == rhs.from_row && lhs.from_col == rhs.from_col &&
           lhs.to_row == rhs.to_row && lhs.to_col == rhs.to_col;
}

class ClassicTransitionHistory {
public:
    enum { CAPACITY = 256 };

    ClassicTransitionHistory() : count_(0), next_(0) {}

    void clear() {
        count_ = 0;
        next_ = 0;
    }

    bool remember(const ClassicTransitionKey& key) {
        for (int i = 0; i < count_; ++i) {
            if (classic_transition_keys_equal(entries_[i], key)) return false;
        }
        if (count_ < CAPACITY) {
            entries_[count_++] = key;
            return true;
        }
        entries_[next_] = key;
        next_ = (next_ + 1) % CAPACITY;
        return true;
    }

private:
    ClassicTransitionKey entries_[CAPACITY];
    int count_;
    int next_;
};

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

enum class SolverMapValidationError : uint8_t {
    NONE = 0,
    EMPTY,
    RAGGED_ROWS,
    UNSUPPORTED_SHAPE,
    PLAYER_COUNT,
    BOX_CAPACITY,
    TARGET_CAPACITY,
    BOMB_CAPACITY,
    DUPLICATE_BOX_ID,
    DUPLICATE_TARGET_ID,
    TOO_MANY_BOXES_FOR_TARGETS,
    UNKNOWN_SYMBOL
};

inline bool solver_map_char_supported(char ch) {
    return ch == '#' || ch == '-' || ch == ' ' || ch == '@' ||
           ch == '$' || ch == '.' || ch == '*' ||
           (ch >= 'A' && ch <= 'J') ||
           (ch >= '0' && ch <= '9');
}

inline bool solver_exact_u16_sequence_equal(const uint16_t* lhs,
                                            int lhs_count,
                                            const uint16_t* rhs,
                                            int rhs_count) {
    if (lhs_count != rhs_count || lhs_count < 0 || !lhs || !rhs) return false;
    for (int i = 0; i < lhs_count; ++i) {
        if (lhs[i] != rhs[i]) return false;
    }
    return true;
}

inline bool solver_exact_u32_sequence_equal(const uint32_t* lhs,
                                            int lhs_count,
                                            const uint32_t* rhs,
                                            int rhs_count) {
    if (lhs_count != rhs_count || lhs_count < 0 || !lhs || !rhs) return false;
    for (int i = 0; i < lhs_count; ++i) {
        if (lhs[i] != rhs[i]) return false;
    }
    return true;
}

struct SolverMapValidationResult {
    SolverMapValidationError error;
    int rows;
    int cols;
    int player_count;
    int box_count;
    int target_count;
    int bomb_count;

    bool valid() const {
        return error == SolverMapValidationError::NONE;
    }
};

inline SolverMapValidationResult solver_validate_map_text(
    const char* map_text,
    int max_rows,
    int max_cols,
    int max_boxes,
    int max_targets,
    int max_bombs) {
    SolverMapValidationResult result = {
        SolverMapValidationError::NONE, 0, 0, 0, 0, 0, 0};
    if (!map_text || !map_text[0]) {
        result.error = SolverMapValidationError::EMPTY;
        return result;
    }

    int current_line_length = 0;
    bool ended_with_newline = false;
    bool ragged = false;
    uint32_t explicit_box_ids = 0u;
    uint32_t explicit_target_ids = 0u;
    bool duplicate_box_id = false;
    bool duplicate_target_id = false;
    bool unknown_symbol = false;

    auto finish_line = [&]() {
        if (result.rows == 0) {
            result.cols = current_line_length;
        } else if (current_line_length != result.cols) {
            ragged = true;
        }
        ++result.rows;
        current_line_length = 0;
    };

    for (const char* p = map_text; *p; ++p) {
        const char ch = *p;
        if (ch == '\r') continue;
        if (ch == '\n') {
            finish_line();
            ended_with_newline = true;
            continue;
        }

        ended_with_newline = false;
        ++current_line_length;
        if (!solver_map_char_supported(ch)) {
            unknown_symbol = true;
        }
        if (ch == '@') {
            ++result.player_count;
        } else if (ch >= 'A' && ch <= 'J') {
            const uint32_t bit = (uint32_t)1u << (ch - 'A');
            duplicate_box_id |= (explicit_box_ids & bit) != 0u;
            explicit_box_ids |= bit;
            ++result.box_count;
        } else if (ch == '$') {
            ++result.box_count;
        } else if (ch >= '0' && ch <= '9') {
            const uint32_t bit = (uint32_t)1u << (ch - '0');
            duplicate_target_id |= (explicit_target_ids & bit) != 0u;
            explicit_target_ids |= bit;
            ++result.target_count;
        } else if (ch == '.') {
            ++result.target_count;
        } else if (ch == '*') {
            ++result.bomb_count;
        }
    }
    if (!ended_with_newline) finish_line();

    if (ragged) {
        result.error = SolverMapValidationError::RAGGED_ROWS;
    } else if (!solver_map_shape_supported(
                   result.rows, result.cols, max_rows, max_cols)) {
        result.error = SolverMapValidationError::UNSUPPORTED_SHAPE;
    } else if (unknown_symbol) {
        result.error = SolverMapValidationError::UNKNOWN_SYMBOL;
    } else if (result.player_count != 1) {
        result.error = SolverMapValidationError::PLAYER_COUNT;
    } else if (result.box_count > max_boxes) {
        result.error = SolverMapValidationError::BOX_CAPACITY;
    } else if (result.target_count > max_targets) {
        result.error = SolverMapValidationError::TARGET_CAPACITY;
    } else if (result.bomb_count > max_bombs) {
        result.error = SolverMapValidationError::BOMB_CAPACITY;
    } else if (duplicate_box_id) {
        result.error = SolverMapValidationError::DUPLICATE_BOX_ID;
    } else if (duplicate_target_id) {
        result.error = SolverMapValidationError::DUPLICATE_TARGET_ID;
    } else if (result.box_count > result.target_count) {
        result.error = SolverMapValidationError::TOO_MANY_BOXES_FOR_TARGETS;
    }
    return result;
}

inline bool solver_map_text_char_at(const char* map_text,
                                    int row,
                                    int col,
                                    char* out) {
    if (!map_text || !out || row < 0 || col < 0) return false;
    int current_row = 0;
    int current_col = 0;
    for (const char* p = map_text; *p; ++p) {
        if (*p == '\r') continue;
        if (*p == '\n') {
            ++current_row;
            current_col = 0;
            continue;
        }
        if (current_row == row && current_col == col) {
            *out = *p;
            return true;
        }
        ++current_col;
    }
    return false;
}

inline bool solver_map_char_blocks_uncover_step(char ch) {
    if (ch == '#' || ch == '$' || ch == '*' || ch == '.') return true;
    if (ch >= 'A' && ch <= 'J') return true;
    if (ch >= '0' && ch <= '9') return true;
    return false;
}

inline bool solver_map_cell_is_inner(int row, int col, int rows, int cols) {
    return row > 0 && col > 0 && row < rows - 1 && col < cols - 1;
}

/* 核验图箱多于点时, 车格常把目的地写成 '@'。从当前 '@' 选一格内圈空地,
 * 不进外圈、墙、箱、炸弹、目的地。方向顺序固定为上/左/下/右。 */
inline bool solver_level_verify_pick_uncover_step(const char* map_text,
                                                  int max_rows,
                                                  int max_cols,
                                                  int* from_row,
                                                  int* from_col,
                                                  int* to_row,
                                                  int* to_col) {
    if (!from_row || !from_col || !to_row || !to_col) return false;
    *from_row = -1;
    *from_col = -1;
    *to_row = -1;
    *to_col = -1;
    const SolverMapValidationResult validation = solver_validate_map_text(
        map_text, max_rows, max_cols, 16, 16, 16);
    if (validation.error != SolverMapValidationError::TOO_MANY_BOXES_FOR_TARGETS ||
        validation.player_count != 1 ||
        !solver_map_cell_is_inner(1, 1, validation.rows, validation.cols)) {
        return false;
    }

    int player_row = -1;
    int player_col = -1;
    for (int r = 0; r < validation.rows; ++r) {
        for (int c = 0; c < validation.cols; ++c) {
            char ch = 0;
            if (!solver_map_text_char_at(map_text, r, c, &ch)) continue;
            if (ch != '@') continue;
            player_row = r;
            player_col = c;
        }
    }
    if (!solver_map_cell_is_inner(
            player_row, player_col, validation.rows, validation.cols)) {
        return false;
    }

    static const int kDr[4] = {-1, 0, 1, 0};
    static const int kDc[4] = {0, -1, 0, 1};
    for (int dir = 0; dir < 4; ++dir) {
        const int nr = player_row + kDr[dir];
        const int nc = player_col + kDc[dir];
        char ch = 0;
        if (!solver_map_cell_is_inner(nr, nc, validation.rows, validation.cols)) {
            continue;
        }
        if (!solver_map_text_char_at(map_text, nr, nc, &ch)) continue;
        if (solver_map_char_blocks_uncover_step(ch)) continue;
        *from_row = player_row;
        *from_col = player_col;
        *to_row = nr;
        *to_col = nc;
        return true;
    }
    return false;
}

inline char solver_anonymous_entity_id(int registration_index) {
    return registration_index >= 0 && registration_index < 26
         ? (char)('a' + registration_index)
         : '?';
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

inline bool solver_augment_requirement_resource(
    const uint32_t* requirement_masks,
    int requirement_index,
    uint32_t available_resources,
    uint32_t* visited_resources,
    int matched_requirement_by_resource[32]) {
    uint32_t candidates = requirement_masks[requirement_index] &
                          available_resources &
                          ~(*visited_resources);
    for (int resource = 0; resource < 32; ++resource) {
        const uint32_t bit = (uint32_t)1u << resource;
        if ((candidates & bit) == 0u) continue;
        *visited_resources |= bit;
        const int displaced = matched_requirement_by_resource[resource];
        if (displaced < 0 ||
            solver_augment_requirement_resource(
                requirement_masks,
                displaced,
                available_resources,
                visited_resources,
                matched_requirement_by_resource)) {
            matched_requirement_by_resource[resource] = requirement_index;
            return true;
        }
    }
    return false;
}

inline bool solver_bomb_use_preserves_requirement_matching(
    const uint32_t* requirement_masks,
    int requirement_count,
    int consumed_resource,
    uint32_t fulfilled_requirements) {
    if (requirement_count <= 0) return true;
    if (!requirement_masks || requirement_count > 32) return false;

    uint32_t available_resources = 0xffffffffu;
    if (consumed_resource >= 0 && consumed_resource < 32) {
        available_resources &= ~((uint32_t)1u << consumed_resource);
    }
    int matched_requirement_by_resource[32];
    for (int resource = 0; resource < 32; ++resource) {
        matched_requirement_by_resource[resource] = -1;
    }
    for (int requirement = 0; requirement < requirement_count; ++requirement) {
        if ((fulfilled_requirements & ((uint32_t)1u << requirement)) != 0u) {
            continue;
        }
        uint32_t visited_resources = 0u;
        if (!solver_augment_requirement_resource(
                requirement_masks,
                requirement,
                available_resources,
                &visited_resources,
                matched_requirement_by_resource)) {
            return false;
        }
    }
    return true;
}

inline bool solver_semantic_pair_is_committed(bool box_verified,
                                               int box_type,
                                               bool target_verified,
                                               int target_type) {
    return box_verified && target_verified &&
           box_type >= 0 && target_type >= 0 &&
           box_type == target_type;
}

inline bool solver_unknown_semantic_pairs_safe_after_bomb(
    int active_box_count,
    int available_target_count,
    int reachable_pair_count,
    bool resource_exhausted) {
    return !resource_exhausted &&
           active_box_count >= 0 &&
           active_box_count == available_target_count &&
           reachable_pair_count == active_box_count * available_target_count;
}

inline bool solver_requirement_masks_have_complete_matching(
    const uint32_t* requirement_masks,
    int requirement_count,
    uint32_t available_resources) {
    if (requirement_count < 0 || requirement_count > 32) return false;
    if (requirement_count == 0) return true;
    if (!requirement_masks) return false;

    int matched_requirement_by_resource[32];
    for (int resource = 0; resource < 32; ++resource) {
        matched_requirement_by_resource[resource] = -1;
    }
    for (int requirement = 0;
         requirement < requirement_count;
         ++requirement) {
        uint32_t visited_resources = 0u;
        if (!solver_augment_requirement_resource(
                requirement_masks,
                requirement,
                available_resources,
                &visited_resources,
                matched_requirement_by_resource)) {
            return false;
        }
    }
    return true;
}

inline bool solver_pair_edge_forced_in_every_complete_matching(
    const uint32_t* box_target_masks,
    int box_count,
    int target_count,
    int box_slot,
    int target_slot) {
    if (!box_target_masks || box_count <= 0 || box_count > 32 ||
        target_count != box_count || target_count > 32 ||
        box_slot < 0 || box_slot >= box_count ||
        target_slot < 0 || target_slot >= target_count) {
        return false;
    }
    const uint32_t target_bit = (uint32_t)1u << target_slot;
    if ((box_target_masks[box_slot] & target_bit) == 0u) return false;
    const uint32_t available_targets = target_count == 32
        ? 0xffffffffu
        : (((uint32_t)1u << target_count) - 1u);
    if (!solver_requirement_masks_have_complete_matching(
            box_target_masks, box_count, available_targets)) {
        return false;
    }

    uint32_t without_edge[32];
    for (int box = 0; box < box_count; ++box) {
        without_edge[box] = box_target_masks[box];
    }
    without_edge[box_slot] &= ~target_bit;
    return !solver_requirement_masks_have_complete_matching(
        without_edge, box_count, available_targets);
}

enum SolverForcedPairInferenceDirection {
    SOLVER_FORCED_PAIR_INFER_NONE = 0,
    SOLVER_FORCED_PAIR_INFER_BOX_FROM_TARGET = 1,
    SOLVER_FORCED_PAIR_INFER_TARGET_FROM_BOX = 2
};

inline SolverForcedPairInferenceDirection
solver_forced_pair_inference_direction(bool box_verified,
                                       int box_type,
                                       bool target_verified,
                                       int target_type) {
    const bool valid_box = box_verified && box_type >= 0;
    const bool valid_target = target_verified && target_type >= 0;
    if (valid_box && !target_verified) {
        return SOLVER_FORCED_PAIR_INFER_TARGET_FROM_BOX;
    }
    if (valid_target && !box_verified) {
        return SOLVER_FORCED_PAIR_INFER_BOX_FROM_TARGET;
    }
    return SOLVER_FORCED_PAIR_INFER_NONE;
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

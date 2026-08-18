#pragma once

struct ReplayObjectSetDiff {
    int removed_index;
    int added_index;
    int removed_count;
    int added_count;
};

template <typename T>
inline bool replay_object_set_contains(const T* values,
                                       int count,
                                       const T& value) {
    if (!values || count <= 0) return false;
    for (int i = 0; i < count; ++i) {
        if (values[i] == value) return true;
    }
    return false;
}

// Bomb coordinates are unique in a valid solver state. Compare them as a set
// because explosion removal uses swap-with-last and may reorder the array.
template <typename T>
inline ReplayObjectSetDiff replay_object_set_diff(const T* before,
                                                  int before_count,
                                                  const T* after,
                                                  int after_count) {
    ReplayObjectSetDiff diff = {-1, -1, 0, 0};
    for (int i = 0; before && i < before_count; ++i) {
        if (!replay_object_set_contains(after, after_count, before[i])) {
            if (diff.removed_index < 0) diff.removed_index = i;
            ++diff.removed_count;
        }
    }
    for (int i = 0; after && i < after_count; ++i) {
        if (!replay_object_set_contains(before, before_count, after[i])) {
            if (diff.added_index < 0) diff.added_index = i;
            ++diff.added_count;
        }
    }
    return diff;
}

inline bool replay_object_diff_is_single_move(ReplayObjectSetDiff diff) {
    return diff.removed_count == 1 && diff.added_count == 1;
}

inline bool replay_object_diff_is_same_set(ReplayObjectSetDiff diff) {
    return diff.removed_count == 0 && diff.added_count == 0;
}

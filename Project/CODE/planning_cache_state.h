#pragma once

#include <stdint.h>

// Monotonic epoch for committed planning state. It is diagnostic state only:
// geometry caches must never use it as a dependency.
class PlanningCommitEpoch {
public:
    PlanningCommitEpoch() : committed_version_(1u) {}

    explicit PlanningCommitEpoch(uint32_t initial_committed_version)
        : committed_version_(initial_committed_version == 0u
                                 ? 1u
                                 : initial_committed_version) {}

    uint32_t committed_version() const {
        return committed_version_;
    }

    void commit_real_state_change() {
        ++committed_version_;
        if (committed_version_ == 0u) committed_version_ = 1u;
    }

private:
    uint32_t committed_version_;
};

// Fixed-size, exact-key goal-distance cache. The key is strictly
// target/rows/cols/walls. The solver capacity retains every target on the
// largest supported board while simulations rotate through target layouts.
template <int MaxRows, int MaxCols, int EntryCount = 2>
class GoalDistanceCache {
public:
    static_assert(MaxRows > 0 && MaxCols > 0 && EntryCount > 0,
                  "GoalDistanceCache dimensions and entry count must be positive");

    GoalDistanceCache() : active_entry_(-1), next_store_(0) {
        for (int i = 0; i < EntryCount; ++i) entries_[i].valid = false;
    }

    template <typename WallCell>
    bool lookup(int target_row,
                int target_col,
                int rows,
                int cols,
                const WallCell walls[MaxRows][MaxCols],
                int16_t out[MaxRows][MaxCols]) {
        const int16_t (*distances)[MaxCols] =
            lookup_view(target_row, target_col, rows, cols, walls);
        if (!distances) return false;
        copy_distances(distances, rows, cols, out);
        return true;
    }

    template <typename WallCell>
    const int16_t (*lookup_view(
        int target_row,
        int target_col,
        int rows,
        int cols,
        const WallCell walls[MaxRows][MaxCols]))[MaxCols] {
        if (!dimensions_supported(rows, cols)) return 0;

        if (active_entry_ >= 0 && active_entry_ < EntryCount &&
            entry_matches(entries_[active_entry_], target_row, target_col,
                          rows, cols, walls)) {
            return entries_[active_entry_].distances;
        }

        for (int i = 0; i < EntryCount; ++i) {
            if (i == active_entry_) continue;
            if (!entry_matches(entries_[i], target_row, target_col,
                               rows, cols, walls)) {
                continue;
            }
            active_entry_ = i;
            return entries_[i].distances;
        }
        return 0;
    }

    template <typename WallCell>
    bool store(int target_row,
               int target_col,
               int rows,
               int cols,
               const WallCell walls[MaxRows][MaxCols],
               const int16_t distances[MaxRows][MaxCols]) {
        if (!dimensions_supported(rows, cols)) return false;

        int selected = -1;
        for (int i = 0; i < EntryCount; ++i) {
            if (entry_matches(entries_[i], target_row, target_col,
                              rows, cols, walls)) {
                selected = i;
                break;
            }
        }
        if (selected < 0) {
            selected = next_store_;
            next_store_ = (next_store_ + 1) % EntryCount;
        }

        Entry& entry = entries_[selected];
        entry.valid = true;
        entry.target_row = target_row;
        entry.target_col = target_col;
        entry.rows = rows;
        entry.cols = cols;
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {
                entry.walls[row][col] = walls[row][col] ? 1u : 0u;
                entry.distances[row][col] = distances[row][col];
            }
        }
        active_entry_ = selected;
        return true;
    }

    // Temporary state changes invalidate only the selected-view hint. Stored
    // exact-geometry entries remain available after the state is restored.
    void invalidate_active_view() {
        active_entry_ = -1;
    }

    void invalidate_all() {
        for (int i = 0; i < EntryCount; ++i) entries_[i].valid = false;
        active_entry_ = -1;
        next_store_ = 0;
    }

    int valid_entry_count() const {
        int count = 0;
        for (int i = 0; i < EntryCount; ++i) {
            if (entries_[i].valid) ++count;
        }
        return count;
    }

private:
    struct Entry {
        bool valid;
        int target_row;
        int target_col;
        int rows;
        int cols;
        uint8_t walls[MaxRows][MaxCols];
        int16_t distances[MaxRows][MaxCols];
    };

    static bool dimensions_supported(int rows, int cols) {
        return rows > 0 && rows <= MaxRows && cols > 0 && cols <= MaxCols;
    }

    template <typename WallCell>
    static bool entry_matches(const Entry& entry,
                              int target_row,
                              int target_col,
                              int rows,
                              int cols,
                              const WallCell walls[MaxRows][MaxCols]) {
        if (!entry.valid ||
            entry.target_row != target_row ||
            entry.target_col != target_col ||
            entry.rows != rows ||
            entry.cols != cols) {
            return false;
        }
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {
                if (entry.walls[row][col] !=
                    (walls[row][col] ? 1u : 0u)) {
                    return false;
                }
            }
        }
        return true;
    }

    static void copy_distances(const int16_t distances[MaxRows][MaxCols],
                               int rows,
                               int cols,
                               int16_t out[MaxRows][MaxCols]) {
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {
                out[row][col] = distances[row][col];
            }
        }
    }

    Entry entries_[EntryCount];
    int active_entry_;
    int next_store_;
};

enum {
    kSolverGoalDistanceCacheMaxRows = 12,
    kSolverGoalDistanceCacheMaxCols = 16,
    kSolverGoalDistanceCacheEntries = 16
};

typedef GoalDistanceCache<kSolverGoalDistanceCacheMaxRows,
                          kSolverGoalDistanceCacheMaxCols,
                          kSolverGoalDistanceCacheEntries>
    SolverGoalDistanceCache;

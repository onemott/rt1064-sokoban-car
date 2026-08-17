#include "planning_cache_state.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

namespace {

enum {
    kMaxRows = kSolverGoalDistanceCacheMaxRows,
    kMaxCols = kSolverGoalDistanceCacheMaxCols,
    kCellCount = kMaxRows * kMaxCols
};

typedef SolverGoalDistanceCache TestGoalDistanceCache;

static void compute_wall_only_distances(
    int target_row,
    int target_col,
    int rows,
    int cols,
    const bool walls[kMaxRows][kMaxCols],
    int16_t out[kMaxRows][kMaxCols]) {
    int queue_row[kCellCount];
    int queue_col[kCellCount];
    int head = 0;
    int tail = 0;

    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) out[row][col] = -1;
    }
    if (target_row < 0 || target_row >= rows ||
        target_col < 0 || target_col >= cols ||
        walls[target_row][target_col]) {
        return;
    }

    out[target_row][target_col] = 0;
    queue_row[tail] = target_row;
    queue_col[tail] = target_col;
    ++tail;
    const int row_delta[4] = {-1, 1, 0, 0};
    const int col_delta[4] = {0, 0, -1, 1};
    while (head < tail) {
        const int row = queue_row[head];
        const int col = queue_col[head];
        ++head;
        for (int direction = 0; direction < 4; ++direction) {
            const int next_row = row + row_delta[direction];
            const int next_col = col + col_delta[direction];
            if (next_row < 0 || next_row >= rows ||
                next_col < 0 || next_col >= cols ||
                walls[next_row][next_col] || out[next_row][next_col] >= 0) {
                continue;
            }
            out[next_row][next_col] = (int16_t)(out[row][col] + 1);
            queue_row[tail] = next_row;
            queue_col[tail] = next_col;
            ++tail;
        }
    }
}

static bool query_goal_distances(
    TestGoalDistanceCache* cache,
    bool cache_enabled,
    int target_row,
    int target_col,
    int rows,
    int cols,
    const bool walls[kMaxRows][kMaxCols],
    int16_t out[kMaxRows][kMaxCols]) {
    if (cache_enabled &&
        cache->lookup(target_row, target_col, rows, cols, walls, out)) {
        return true;
    }

    compute_wall_only_distances(target_row, target_col, rows, cols, walls, out);
    if (cache_enabled) {
        assert(cache->store(target_row, target_col, rows, cols, walls, out));
    }
    return false;
}

static void assert_equal(const int16_t lhs[kMaxRows][kMaxCols],
                         const int16_t rhs[kMaxRows][kMaxCols],
                         int rows,
                         int cols) {
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) assert(lhs[row][col] == rhs[row][col]);
    }
}

static void test_cache_lifecycle_and_geometry_key() {
    const int rows = 6;
    const int cols = 7;
    const int target_row = 2;
    const int target_col = 3;
    bool walls_a[kMaxRows][kMaxCols] = {};
    bool walls_b[kMaxRows][kMaxCols] = {};
    int16_t distances[kMaxRows][kMaxCols];
    TestGoalDistanceCache cache;
    PlanningCommitEpoch epoch;

    assert(epoch.committed_version() == 1u);
    assert(!query_goal_distances(&cache, true, target_row, target_col,
                                 rows, cols, walls_a, distances));
    assert(query_goal_distances(&cache, true, target_row, target_col,
                                rows, cols, walls_a, distances));
    const int16_t (*cached_view)[kMaxCols] =
        cache.lookup_view(target_row, target_col, rows, cols, walls_a);
    assert(cached_view != NULL);
    assert_equal(cached_view, distances, rows, cols);

    const uint32_t before_commit = epoch.committed_version();
    epoch.commit_real_state_change();
    assert(epoch.committed_version() == before_commit + 1u);
    assert(query_goal_distances(&cache, true, target_row, target_col,
                                rows, cols, walls_a, distances));

    const int changed_row = (target_row + 1) % rows;
    const int changed_col = (target_col + 2) % cols;
    walls_b[changed_row][changed_col] = true;
    const uint32_t before_simulation = epoch.committed_version();
    cache.invalidate_active_view();
    assert(epoch.committed_version() == before_simulation);
    assert(!query_goal_distances(&cache, true, target_row, target_col,
                                 rows, cols, walls_b, distances));
    assert(query_goal_distances(&cache, true, target_row, target_col,
                                rows, cols, walls_b, distances));

    cache.invalidate_active_view();
    assert(query_goal_distances(&cache, true, target_row, target_col,
                                rows, cols, walls_a, distances));
    assert(cache.valid_entry_count() == 2);

    const int other_target_row = (target_row + 2) % rows;
    const int other_target_col = (target_col + 3) % cols;
    assert(!query_goal_distances(&cache, true,
                                 other_target_row, other_target_col,
                                 rows, cols, walls_a, distances));
    assert(query_goal_distances(&cache, true,
                                other_target_row, other_target_col,
                                rows, cols, walls_a, distances));

    assert(!query_goal_distances(&cache, true,
                                 target_row, target_col,
                                 rows - 1, cols, walls_a, distances));
    assert(!query_goal_distances(&cache, true,
                                 target_row, target_col,
                                 rows, cols - 1, walls_a, distances));
}

static void test_uint32_wrap_rule() {
    PlanningCommitEpoch epoch(UINT32_MAX);
    epoch.commit_real_state_change();
    assert(epoch.committed_version() == 1u);
}

static void test_cache_toggle_preserves_bfs_results() {
    for (int sample = 0; sample < 12; ++sample) {
        bool walls[kMaxRows][kMaxCols] = {};
        int16_t cached[kMaxRows][kMaxCols];
        int16_t uncached[kMaxRows][kMaxCols];
        const int rows = 5 + sample % 4;
        const int cols = 6 + sample % 4;
        const int target_row = (sample * 3 + 1) % rows;
        const int target_col = (sample * 5 + 2) % cols;
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {
                walls[row][col] =
                    (row * 11 + col * 7 + sample * 5) % 17 == 0;
            }
        }
        walls[target_row][target_col] = false;

        TestGoalDistanceCache enabled_cache;
        TestGoalDistanceCache disabled_cache;
        assert(!query_goal_distances(&enabled_cache, true,
                                     target_row, target_col, rows, cols,
                                     walls, cached));
        assert(!query_goal_distances(&disabled_cache, false,
                                     target_row, target_col, rows, cols,
                                     walls, uncached));
        assert_equal(cached, uncached, rows, cols);
        assert(query_goal_distances(&enabled_cache, true,
                                    target_row, target_col, rows, cols,
                                    walls, cached));
        assert(!query_goal_distances(&disabled_cache, false,
                                     target_row, target_col, rows, cols,
                                     walls, uncached));
        assert_equal(cached, uncached, rows, cols);
        assert(disabled_cache.valid_entry_count() == 0);
    }
}

}  // namespace

int main() {
    test_cache_lifecycle_and_geometry_key();
    test_uint32_wrap_rule();
    test_cache_toggle_preserves_bfs_results();
    printf("goal_distance_cache_state_test: PASS (epoch_size=%u cache_size=%u)\n",
           (unsigned)sizeof(PlanningCommitEpoch),
           (unsigned)sizeof(TestGoalDistanceCache));
    return 0;
}

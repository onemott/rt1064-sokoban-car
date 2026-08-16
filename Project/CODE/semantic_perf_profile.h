#pragma once

#include <stdint.h>

enum SemanticPerfMetric {
    SEMANTIC_PERF_SUBTASK_FULL = 0,
    SEMANTIC_PERF_SUBTASK_REACH,
    SEMANTIC_PERF_SUBTASK_KEY,
    SEMANTIC_PERF_SUBTASK_SETUP,
    SEMANTIC_PERF_SUBTASK_DIRECT,
    SEMANTIC_PERF_SUBTASK_PLAYER_FLOOD,
    SEMANTIC_PERF_SUBTASK_DIRECTION_ORDER,
    SEMANTIC_PERF_SUBTASK_PLAYER_PATH,
    SEMANTIC_PERF_SUBTASK_TRANSITION,
    SEMANTIC_PERF_SUBTASK_FINISH,
    SEMANTIC_PERF_GOAL_DISTANCE,
    SEMANTIC_PERF_BFS_PATH,
    SEMANTIC_PERF_OBSERVATION_PLAN,
    SEMANTIC_PERF_UNCERTAIN_PREFIX,
    SEMANTIC_PERF_PREID_CANDIDATE,
    SEMANTIC_PERF_PHASE2_SELECT,
    SEMANTIC_PERF_GRAPH_REACH_REPORT,
    SEMANTIC_PERF_PHYSICAL_REACH_REPORT,
    SEMANTIC_PERF_PHASE2_SEQUENCE,
    SEMANTIC_PERF_PHASE2_BOX_SELECT,
    SEMANTIC_PERF_BOMB_ROUTE_SELECT,
    SEMANTIC_PERF_METRIC_COUNT
};

struct SemanticPerfSample {
    uint32_t calls;
    uint32_t total_ms;
    uint32_t max_ms;
    uint64_t total_cycles;
    uint32_t max_cycles;
    uint32_t work_units;
    uint32_t cache_hits;

    void reset() {
        calls = 0u;
        total_ms = 0u;
        max_ms = 0u;
        total_cycles = 0u;
        max_cycles = 0u;
        work_units = 0u;
        cache_hits = 0u;
    }

    void record(uint32_t elapsed_ms, uint32_t work) {
        ++calls;
        total_ms += elapsed_ms;
        if (elapsed_ms > max_ms) max_ms = elapsed_ms;
        work_units += work;
    }
};

struct SemanticPerfProfile {
    SemanticPerfSample samples[SEMANTIC_PERF_METRIC_COUNT];

    void reset() {
        for (int i = 0; i < SEMANTIC_PERF_METRIC_COUNT; ++i) {
            samples[i].reset();
        }
    }

    void record(SemanticPerfMetric metric,
                uint32_t elapsed_ms,
                uint32_t work = 0u) {
        samples[static_cast<int>(metric)].record(elapsed_ms, work);
    }

    void record_cache_hit(SemanticPerfMetric metric) {
        ++samples[static_cast<int>(metric)].cache_hits;
    }

    void record_cycles(SemanticPerfMetric metric,
                       uint32_t elapsed_cycles,
                       uint32_t work = 0u) {
        SemanticPerfSample& sample = samples[static_cast<int>(metric)];
        ++sample.calls;
        sample.total_cycles += elapsed_cycles;
        if (elapsed_cycles > sample.max_cycles) {
            sample.max_cycles = elapsed_cycles;
        }
        sample.work_units += work;
    }

    const SemanticPerfSample& sample(SemanticPerfMetric metric) const {
        return samples[static_cast<int>(metric)];
    }
};

inline uint32_t semantic_perf_elapsed_ms(uint32_t start_tick,
                                         uint32_t end_tick) {
    return end_tick - start_tick;
}

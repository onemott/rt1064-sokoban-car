#pragma once

#include <stdint.h>
#include <string.h>

#include "point.h"

#define CLASSIC_RUNTIME_PLAN_FORMAT_VERSION 1u
#define CLASSIC_RUNTIME_PLAN_CACHE_CAPACITY 32
#define CLASSIC_RUNTIME_PLAN_MAX_OBJECTS 16
#define CLASSIC_RUNTIME_PLAN_MAX_ROWS 12
#define CLASSIC_RUNTIME_PLAN_MAX_COLS 16
#define CLASSIC_RUNTIME_PLAN_WALL_BYTES 24
#define CLASSIC_RUNTIME_PLAN_MAX_ACTIONS 512
#define CLASSIC_RUNTIME_PLAN_MAX_CHUNKS 64
#define CLASSIC_RUNTIME_PLAN_MAX_BOUNDARIES 64
#define CLASSIC_PLAN_PIPELINE_CONTRACT_VERSION 2u

struct ClassicRuntimePlanObjectState {
    point pos;
    uint8_t state;
};

struct ClassicRuntimePlanKey {
    uint32_t format_version;
    uint32_t rule_signature;
    uint8_t rows;
    uint8_t cols;
    uint8_t mode;
    uint8_t player_heading;
    point player;
    uint8_t wall_bits[CLASSIC_RUNTIME_PLAN_WALL_BYTES];
    uint8_t box_count;
    ClassicRuntimePlanObjectState boxes[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS];
    uint8_t target_count;
    ClassicRuntimePlanObjectState targets[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS];
    uint8_t bomb_count;
    ClassicRuntimePlanObjectState bombs[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS];
};

inline void classic_runtime_plan_key_clear(ClassicRuntimePlanKey* key) {
    if (key == 0) return;
    key->format_version = 0u;
    key->rule_signature = 0u;
    key->rows = 0u;
    key->cols = 0u;
    key->mode = 0u;
    key->player_heading = 0u;
    key->player = point(-1, -1);
    memset(key->wall_bits, 0, sizeof(key->wall_bits));
    key->box_count = 0u;
    key->target_count = 0u;
    key->bomb_count = 0u;
    for (int i = 0; i < CLASSIC_RUNTIME_PLAN_MAX_OBJECTS; ++i) {
        key->boxes[i].pos = point(-1, -1);
        key->boxes[i].state = 0u;
        key->targets[i].pos = point(-1, -1);
        key->targets[i].state = 0u;
        key->bombs[i].pos = point(-1, -1);
        key->bombs[i].state = 0u;
    }
}

inline bool classic_runtime_plan_key_point_valid(
    const ClassicRuntimePlanKey& key,
    point value) {
    return value.x >= 0 && value.x < key.rows &&
           value.y >= 0 && value.y < key.cols;
}

inline bool classic_runtime_plan_key_set_wall(
    ClassicRuntimePlanKey* key,
    int row,
    int col,
    bool wall) {
    if (key == 0 || row < 0 || col < 0 ||
        row >= CLASSIC_RUNTIME_PLAN_MAX_ROWS ||
        col >= CLASSIC_RUNTIME_PLAN_MAX_COLS) {
        return false;
    }
    const int bit = row * CLASSIC_RUNTIME_PLAN_MAX_COLS + col;
    const uint8_t mask = (uint8_t)(1u << (bit & 7));
    if (wall) {
        key->wall_bits[bit >> 3] |= mask;
    } else {
        key->wall_bits[bit >> 3] &= (uint8_t)~mask;
    }
    return true;
}

inline bool classic_runtime_plan_key_wall(
    const ClassicRuntimePlanKey& key,
    int row,
    int col) {
    if (row < 0 || col < 0 ||
        row >= CLASSIC_RUNTIME_PLAN_MAX_ROWS ||
        col >= CLASSIC_RUNTIME_PLAN_MAX_COLS) {
        return false;
    }
    const int bit = row * CLASSIC_RUNTIME_PLAN_MAX_COLS + col;
    return (key.wall_bits[bit >> 3] &
            (uint8_t)(1u << (bit & 7))) != 0u;
}

inline bool classic_runtime_plan_key_add_object(
    ClassicRuntimePlanObjectState* values,
    uint8_t* count,
    const ClassicRuntimePlanKey& key,
    point pos,
    uint8_t state) {
    if (values == 0 || count == 0 ||
        *count >= CLASSIC_RUNTIME_PLAN_MAX_OBJECTS ||
        !classic_runtime_plan_key_point_valid(key, pos)) {
        return false;
    }
    values[*count].pos = pos;
    values[*count].state = state;
    ++(*count);
    return true;
}

inline bool classic_runtime_plan_key_add_box(
    ClassicRuntimePlanKey* key,
    point pos,
    bool active) {
    return key != 0 && classic_runtime_plan_key_add_object(
        key->boxes, &key->box_count, *key, pos, active ? 1u : 0u);
}

inline bool classic_runtime_plan_key_add_target(
    ClassicRuntimePlanKey* key,
    point pos,
    bool occupied) {
    return key != 0 && classic_runtime_plan_key_add_object(
        key->targets, &key->target_count, *key, pos, occupied ? 1u : 0u);
}

inline bool classic_runtime_plan_key_add_bomb(
    ClassicRuntimePlanKey* key,
    point pos) {
    return key != 0 && classic_runtime_plan_key_add_object(
        key->bombs, &key->bomb_count, *key, pos, 0u);
}

inline bool classic_runtime_plan_object_less(
    const ClassicRuntimePlanObjectState& lhs,
    const ClassicRuntimePlanObjectState& rhs) {
    if (lhs.pos.x != rhs.pos.x) return lhs.pos.x < rhs.pos.x;
    if (lhs.pos.y != rhs.pos.y) return lhs.pos.y < rhs.pos.y;
    return lhs.state < rhs.state;
}

inline void classic_runtime_plan_sort_objects(
    ClassicRuntimePlanObjectState* values,
    int count) {
    if (values == 0) return;
    for (int i = 1; i < count; ++i) {
        ClassicRuntimePlanObjectState value = values[i];
        int j = i;
        while (j > 0 && classic_runtime_plan_object_less(value,
                                                          values[j - 1])) {
            values[j] = values[j - 1];
            --j;
        }
        values[j] = value;
    }
}

inline void classic_runtime_plan_key_normalize(ClassicRuntimePlanKey* key) {
    if (key == 0) return;
    classic_runtime_plan_sort_objects(key->boxes, key->box_count);
    classic_runtime_plan_sort_objects(key->targets, key->target_count);
    classic_runtime_plan_sort_objects(key->bombs, key->bomb_count);
}

inline bool classic_runtime_plan_objects_equal(
    const ClassicRuntimePlanObjectState* lhs,
    const ClassicRuntimePlanObjectState* rhs,
    int count) {
    for (int i = 0; i < count; ++i) {
        if (lhs[i].pos != rhs[i].pos || lhs[i].state != rhs[i].state) {
            return false;
        }
    }
    return true;
}

inline bool classic_runtime_plan_key_equal(
    const ClassicRuntimePlanKey& lhs,
    const ClassicRuntimePlanKey& rhs) {
    if (lhs.format_version != rhs.format_version ||
        lhs.rule_signature != rhs.rule_signature ||
        lhs.rows != rhs.rows || lhs.cols != rhs.cols ||
        lhs.mode != rhs.mode ||
        lhs.player_heading != rhs.player_heading ||
        lhs.player != rhs.player ||
        lhs.box_count != rhs.box_count ||
        lhs.target_count != rhs.target_count ||
        lhs.bomb_count != rhs.bomb_count ||
        memcmp(lhs.wall_bits, rhs.wall_bits,
               CLASSIC_RUNTIME_PLAN_WALL_BYTES) != 0) {
        return false;
    }
    return classic_runtime_plan_objects_equal(lhs.boxes, rhs.boxes,
                                               lhs.box_count) &&
           classic_runtime_plan_objects_equal(lhs.targets, rhs.targets,
                                               lhs.target_count) &&
           classic_runtime_plan_objects_equal(lhs.bombs, rhs.bombs,
                                               lhs.bomb_count);
}

inline uint32_t classic_runtime_plan_hash_byte(uint32_t hash,
                                               uint8_t value) {
    return (hash ^ value) * 16777619u;
}

inline uint32_t classic_runtime_plan_hash_u32(uint32_t hash,
                                              uint32_t value) {
    for (int shift = 0; shift < 32; shift += 8) {
        hash = classic_runtime_plan_hash_byte(
            hash, (uint8_t)((value >> shift) & 0xffu));
    }
    return hash;
}

inline uint32_t classic_runtime_plan_key_hash(
    const ClassicRuntimePlanKey& key) {
    uint32_t hash = 2166136261u;
    hash = classic_runtime_plan_hash_u32(hash, key.format_version);
    hash = classic_runtime_plan_hash_u32(hash, key.rule_signature);
    hash = classic_runtime_plan_hash_byte(hash, key.rows);
    hash = classic_runtime_plan_hash_byte(hash, key.cols);
    hash = classic_runtime_plan_hash_byte(hash, key.mode);
    hash = classic_runtime_plan_hash_byte(hash, key.player_heading);
    hash = classic_runtime_plan_hash_byte(hash, (uint8_t)key.player.x);
    hash = classic_runtime_plan_hash_byte(hash, (uint8_t)key.player.y);
    for (int i = 0; i < CLASSIC_RUNTIME_PLAN_WALL_BYTES; ++i) {
        hash = classic_runtime_plan_hash_byte(hash, key.wall_bits[i]);
    }
    const ClassicRuntimePlanObjectState* groups[3] = {
        key.boxes, key.targets, key.bombs
    };
    const uint8_t counts[3] = {
        key.box_count, key.target_count, key.bomb_count
    };
    for (int group = 0; group < 3; ++group) {
        hash = classic_runtime_plan_hash_byte(hash, counts[group]);
        for (int i = 0; i < counts[group]; ++i) {
            hash = classic_runtime_plan_hash_byte(
                hash, (uint8_t)groups[group][i].pos.x);
            hash = classic_runtime_plan_hash_byte(
                hash, (uint8_t)groups[group][i].pos.y);
            hash = classic_runtime_plan_hash_byte(hash,
                                                  groups[group][i].state);
        }
    }
    return hash;
}

inline bool classic_runtime_plan_candidate_should_replace(
    bool existing_valid,
    int existing_distance,
    int existing_action_count,
    int candidate_distance,
    int candidate_action_count) {
    if (candidate_distance < 0 || candidate_action_count <= 0) return false;
    if (!existing_valid) return true;
    if (candidate_distance != existing_distance) {
        return candidate_distance < existing_distance;
    }
    return candidate_action_count < existing_action_count;
}

inline bool classic_runtime_plan_storage_fits(int action_count,
                                              int chunk_count,
                                              int boundary_count) {
    return action_count > 0 &&
           action_count <= CLASSIC_RUNTIME_PLAN_MAX_ACTIONS &&
           chunk_count > 0 &&
           chunk_count <= CLASSIC_RUNTIME_PLAN_MAX_CHUNKS &&
           boundary_count >= 0 &&
           boundary_count <= CLASSIC_RUNTIME_PLAN_MAX_BOUNDARIES;
}

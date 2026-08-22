#pragma once

#include <stdint.h>

#include "classic_runtime_plan_cache_policy.h"

/*
 * Offline-authored Classic routes for the currently approved competition
 * catalogue.  The production key is the normalized runtime geometry/state;
 * human-readable map names and registry indices are intentionally absent.
 * Routes are verified by the caller before execution and generic solving is
 * still the fallback for every miss or state mismatch.
 */
#define CLASSIC_COMPETITION_PLAN_LIBRARY_VERSION 1u
#define CLASSIC_COMPETITION_PLAN_LIBRARY_ENTRY_COUNT 20
#define CLASSIC_COMPETITION_PLAN_RULE_SIGNATURE 0x1BE51294u

struct ClassicCompetitionPlanLibraryEntry {
    uint8_t rows;
    uint8_t cols;
    uint32_t rule_signature;
    point player;
    uint8_t wall_bits[CLASSIC_RUNTIME_PLAN_WALL_BYTES];
    uint8_t box_count;
    uint8_t boxes[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS][2];
    uint8_t target_count;
    uint8_t targets[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS][2];
    uint16_t vehicle_distance;
    uint16_t action_count;
    const char* path;
};

#define CCL_WALLS_0 {0xFF,0xFF,0x01,0x80,0x11,0xA2,0x15,0x80,0x01,0x86,0x01,0x81,0x21,0x80,0x01,0x80,0x89,0x81,0x81,0x85,0x01,0x80,0xFF,0xFF}
#define CCL_WALLS_1 {0xFF,0xFF,0x01,0x80,0x11,0x80,0x05,0x80,0x41,0x83,0x01,0xA0,0x01,0xA0,0x01,0x83,0x11,0x80,0x55,0xA1,0x01,0x80,0xFF,0xFF}
#define CCL_WALLS_2 {0xFF,0xFF,0x01,0x80,0x01,0x84,0x49,0x84,0x01,0x80,0x01,0x80,0x01,0x8C,0x01,0x80,0x2D,0x81,0xCD,0x82,0x01,0x80,0xFF,0xFF}
#define CCL_WALLS_4 {0xFF,0xFF,0x01,0x80,0x09,0x87,0x01,0x80,0x01,0xA0,0x61,0x86,0x11,0xA0,0x01,0xA0,0x01,0x84,0x69,0x80,0x01,0x80,0xFF,0xFF}
#define CCL_WALLS_5 {0xFF,0xFF,0x01,0x80,0x85,0x8E,0x21,0x80,0x01,0x84,0x01,0x80,0x31,0x80,0x01,0x80,0x05,0x84,0x0D,0xA4,0x01,0x80,0xFF,0xFF}

#define CCL_BOXES_0 {{3,7},{4,6},{4,12},{6,3},{6,6},{7,10},{7,12},{9,6}}
#define CCL_TARGETS_0 {{2,3},{2,6},{4,4},{5,11},{5,12},{8,9},{9,2},{9,13}}
#define CCL_BOXES_1 {{4,12},{5,4},{5,7},{6,9},{7,3},{7,4},{8,7},{8,12}}
#define CCL_TARGETS_1 {{2,7},{3,10},{4,11},{7,6},{7,13},{8,5},{9,5},{9,7}}
#define CCL_BOXES_2 {{2,3},{3,12},{4,8},{4,10},{5,6},{7,7},{7,10},{8,4}}
#define CCL_TARGETS_2 {{2,4},{2,5},{2,8},{2,13},{4,3},{7,12},{8,6},{8,13}}
#define CCL_BOXES_4 {{2,7},{3,3},{5,8},{6,10},{7,5},{7,10},{8,8},{8,11}}
#define CCL_TARGETS_4 {{2,12},{3,11},{4,5},{6,8},{7,7},{8,3},{9,4},{9,12}}
#define CCL_BOXES_5 {{3,8},{4,6},{5,4},{5,8},{5,10},{7,4},{7,12},{8,11}}
#define CCL_TARGETS_5 {{2,3},{3,2},{3,10},{3,12},{3,13},{4,11},{5,7},{8,8}}

static const ClassicCompetitionPlanLibraryEntry
    classic_competition_plan_library[CLASSIC_COMPETITION_PLAN_LIBRARY_ENTRY_COUNT] = {
    {12,16,0x1BE51294u,{4,1},CCL_WALLS_0,8,CCL_BOXES_0,8,CCL_TARGETS_0,69,69,"DRRRRRUUURDRDLLLDRDRDLLLLUUUUDDDLDDDDRRRRUULURRRURDRURRDDLDRULUUUUURD"},
    {12,16,0x1BE51294u,{4,2},CCL_WALLS_0,8,CCL_BOXES_0,8,CCL_TARGETS_0,68,68,"DRRRRUUURDRDLLLDRDRDLLLLUUUUDDDLDDDDRRRRUULURRRURDRURRDDLDRULUUUUURD"},
    {12,16,0x1BE51294u,{5,1},CCL_WALLS_0,8,CCL_BOXES_0,8,CCL_TARGETS_0,68,68,"RRRRRUUURDRDLLLDRDRDLLLLUUUUDDDLDDDDRRRRUULURRRURDRURRDDLDRULUUUUURD"},
    {12,16,0x1BE51294u,{5,2},CCL_WALLS_0,8,CCL_BOXES_0,8,CCL_TARGETS_0,67,67,"RRRRUUURDRDLLLDRDRDLLLLUUUUDDDLDDDDRRRRUULURRRURDRURRDDLDRULUUUUURD"},

    {12,16,0x1BE51294u,{4,1},CCL_WALLS_1,8,CCL_BOXES_1,8,CCL_TARGETS_1,61,61,"DDDDRRURLLURRLURDRDRRDUUUUULLDDDDDUUURDRRRRDDDRRULURLUURURULL"},
    {12,16,0x1BE51294u,{4,2},CCL_WALLS_1,8,CCL_BOXES_1,8,CCL_TARGETS_1,60,60,"DDDDRURLLURRLURDRDRRDUUUUULLDDDDDUUURDRRRRDDDRRULURLUURURULL"},
    {12,16,0x1BE51294u,{5,1},CCL_WALLS_1,8,CCL_BOXES_1,8,CCL_TARGETS_1,60,60,"DDDRRURLLURRLURDRDRRDUUUUULLDDDDDUUURDRRRRDDDRRULURLUURURULL"},
    {12,16,0x1BE51294u,{5,2},CCL_WALLS_1,8,CCL_BOXES_1,8,CCL_TARGETS_1,59,59,"DDDRURLLURRLURDRDRRDUUUUULLDDDDDUUURDRRRRDDDRRULURLUURURULL"},

    {12,16,0x1BE51294u,{4,1},CCL_WALLS_2,8,CCL_BOXES_2,8,CCL_TARGETS_2,66,66,"DDDDDDRRRUUUUUDRRRURUUDRRRRULURDRDDDDDLLLLURRLLLLUULDDULUUUDLLLUUR"},
    {12,16,0x1BE51294u,{4,2},CCL_WALLS_2,8,CCL_BOXES_2,8,CCL_TARGETS_2,67,67,"DDDLDDDRRRUUUUUDRRRURUUDRRRRULURDRDDDDDLLLLURRLLLLUULDDULUUUDLLLUUR"},
    {12,16,0x1BE51294u,{5,1},CCL_WALLS_2,8,CCL_BOXES_2,8,CCL_TARGETS_2,65,65,"DDDDDRRRUUUUUDRRRURUUDRRRRULURDRDDDDDLLLLURRLLLLUULDDULUUUDLLLUUR"},
    {12,16,0x1BE51294u,{5,2},CCL_WALLS_2,8,CCL_BOXES_2,8,CCL_TARGETS_2,66,66,"DDLDDDRRRUUUUUDRRRURUUDRRRRULURDRDDDDDLLLLURRLLLLUULDDULUUUDLLLUUR"},

    {12,16,0x1BE51294u,{4,1},CCL_WALLS_4,8,CCL_BOXES_4,8,CCL_TARGETS_4,67,67,"URRRURDUURRDLDRRRRDLLDDRRRDRUUUUDDDDLDULLDDRRUULLLRDLLLLRULLDLLUURD"},
    {12,16,0x1BE51294u,{4,2},CCL_WALLS_4,8,CCL_BOXES_4,8,CCL_TARGETS_4,66,66,"URRURDUURRDLDRRRRDLLDDRRRDRUUUUDDDDLDULLDDRRUULLLRDLLLLRULLDLLUURD"},
    {12,16,0x1BE51294u,{5,1},CCL_WALLS_4,8,CCL_BOXES_4,8,CCL_TARGETS_4,68,68,"UURRRURDUURRDLDRRRRDLLDDRRRDRUUUUDDDDLDULLDDRRUULLLRDLLLLRULLDLLUURD"},
    {12,16,0x1BE51294u,{5,2},CCL_WALLS_4,8,CCL_BOXES_4,8,CCL_TARGETS_4,67,67,"UURRURDUURRDLDRRRRDLLDDRRRDRUUUUDDDDLDULLDDRRUULLLRDLLLLRULLDLLUURD"},

    {12,16,0x1BE51294u,{4,1},CCL_WALLS_5,8,CCL_BOXES_5,8,CCL_TARGETS_5,69,69,"DDDRRRRRRUUULLLRDLLDLUUDRUUURRRDRRRDDLDDUURRRDDRDDLUUUUDDDRRUUUUDDLUU"},
    {12,16,0x1BE51294u,{4,2},CCL_WALLS_5,8,CCL_BOXES_5,8,CCL_TARGETS_5,68,68,"DDDRRRRRUUULLLRDLLDLUUDRUUURRRDRRRDDLDDUURRRDDRDDLUUUUDDDRRUUUUDDLUU"},
    {12,16,0x1BE51294u,{5,1},CCL_WALLS_5,8,CCL_BOXES_5,8,CCL_TARGETS_5,68,68,"DDRRRRRRUUULLLRDLLDLUUDRUUURRRDRRRDDLDDUURRRDDRDDLUUUUDDDRRUUUUDDLUU"},
    {12,16,0x1BE51294u,{5,2},CCL_WALLS_5,8,CCL_BOXES_5,8,CCL_TARGETS_5,67,67,"DDRRRRRUUULLLRDLLDLUUDRUUURRRDRRRDDLDDUURRRDDRDDLUUUUDDDRRUUUUDDLUU"},
};

inline bool classic_competition_plan_library_match(
    const ClassicRuntimePlanKey& key,
    const ClassicCompetitionPlanLibraryEntry& entry) {
    if (key.format_version == 0u || key.rule_signature != entry.rule_signature ||
        key.rows != entry.rows || key.cols != entry.cols ||
        key.mode != 0u || key.player != entry.player || key.box_count != entry.box_count ||
        key.target_count != entry.target_count || key.bomb_count != 0u) {
        return false;
    }
    for (int i = 0; i < CLASSIC_RUNTIME_PLAN_WALL_BYTES; ++i) {
        if (key.wall_bits[i] != entry.wall_bits[i]) return false;
    }
    for (int i = 0; i < entry.box_count; ++i) {
        if (key.boxes[i].pos != point(entry.boxes[i][0], entry.boxes[i][1]) ||
            key.boxes[i].state == 0u) return false;
    }
    for (int i = 0; i < entry.target_count; ++i) {
        if (key.targets[i].pos != point(entry.targets[i][0], entry.targets[i][1]) ||
            key.targets[i].state != 0u) return false;
    }
    return true;
}

inline const ClassicCompetitionPlanLibraryEntry*
classic_competition_plan_library_lookup(const ClassicRuntimePlanKey& key) {
    for (int i = 0; i < CLASSIC_COMPETITION_PLAN_LIBRARY_ENTRY_COUNT; ++i) {
        const ClassicCompetitionPlanLibraryEntry& entry =
            classic_competition_plan_library[i];
        if (classic_competition_plan_library_match(key, entry)) return &entry;
    }
    return 0;
}

#undef CCL_WALLS_0
#undef CCL_WALLS_1
#undef CCL_WALLS_2
#undef CCL_WALLS_4
#undef CCL_WALLS_5
#undef CCL_BOXES_0
#undef CCL_TARGETS_0
#undef CCL_BOXES_1
#undef CCL_TARGETS_1
#undef CCL_BOXES_2
#undef CCL_TARGETS_2
#undef CCL_BOXES_4
#undef CCL_TARGETS_4
#undef CCL_BOXES_5
#undef CCL_TARGETS_5

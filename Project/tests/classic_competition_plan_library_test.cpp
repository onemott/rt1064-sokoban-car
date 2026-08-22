#include "../CODE/classic_competition_plan_library.h"

#include <cstdio>
#include <cstring>

namespace {
int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        std::printf("FAIL: %s\n", message);
    }
}

ClassicRuntimePlanKey key_for(
    const ClassicCompetitionPlanLibraryEntry& entry);

point direction_for(char action) {
    if (action == 'U') return point(-1, 0);
    if (action == 'D') return point(1, 0);
    if (action == 'L') return point(0, -1);
    if (action == 'R') return point(0, 1);
    return point(0, 0);
}

int active_box_at(const point* boxes,
                  const bool* active,
                  int box_count,
                  point pos) {
    for (int i = 0; i < box_count; ++i) {
        if (active[i] && boxes[i] == pos) return i;
    }
    return -1;
}

bool route_completes_entry(const ClassicCompetitionPlanLibraryEntry& entry) {
    const ClassicRuntimePlanKey key = key_for(entry);
    point boxes[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS];
    bool active[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS] = {};
    bool target_available[CLASSIC_RUNTIME_PLAN_MAX_OBJECTS] = {};
    for (int i = 0; i < entry.box_count; ++i) {
        boxes[i] = point(entry.boxes[i][0], entry.boxes[i][1]);
        active[i] = true;
    }
    for (int i = 0; i < entry.target_count; ++i) {
        target_available[i] = true;
    }

    point player = entry.player;
    for (const char* cursor = entry.path; *cursor != '\0'; ++cursor) {
        if (*cursor != 'U' && *cursor != 'D' &&
            *cursor != 'L' && *cursor != 'R') {
            return false;
        }
        const point direction = direction_for(*cursor);
        const point destination(
            (int8_t)(player.x + direction.x),
            (int8_t)(player.y + direction.y));
        if (!classic_runtime_plan_key_point_valid(key, destination) ||
            classic_runtime_plan_key_wall(key,
                                          destination.x,
                                          destination.y)) {
            return false;
        }

        const int pushed_box = active_box_at(
            boxes, active, entry.box_count, destination);
        if (pushed_box >= 0) {
            const point box_destination(
                (int8_t)(destination.x + direction.x),
                (int8_t)(destination.y + direction.y));
            if (!classic_runtime_plan_key_point_valid(key, box_destination) ||
                classic_runtime_plan_key_wall(key,
                                              box_destination.x,
                                              box_destination.y) ||
                active_box_at(boxes,
                              active,
                              entry.box_count,
                              box_destination) >= 0) {
                return false;
            }
            boxes[pushed_box] = box_destination;
            for (int t = 0; t < entry.target_count; ++t) {
                if (target_available[t] &&
                    point(entry.targets[t][0], entry.targets[t][1]) ==
                        box_destination) {
                    target_available[t] = false;
                    active[pushed_box] = false;
                    break;
                }
            }
        }
        player = destination;
    }

    for (int i = 0; i < entry.box_count; ++i) {
        if (active[i]) return false;
    }
    for (int i = 0; i < entry.target_count; ++i) {
        if (target_available[i]) return false;
    }
    return true;
}

ClassicRuntimePlanKey key_for(
    const ClassicCompetitionPlanLibraryEntry& entry) {
    ClassicRuntimePlanKey key;
    classic_runtime_plan_key_clear(&key);
    key.format_version = CLASSIC_RUNTIME_PLAN_FORMAT_VERSION;
    key.rule_signature = CLASSIC_COMPETITION_PLAN_RULE_SIGNATURE;
    key.rows = entry.rows;
    key.cols = entry.cols;
    key.mode = 0u;
    key.player = entry.player;
    for (int i = 0; i < CLASSIC_RUNTIME_PLAN_WALL_BYTES; ++i) {
        key.wall_bits[i] = entry.wall_bits[i];
    }
    for (int i = 0; i < entry.box_count; ++i) {
        expect(classic_runtime_plan_key_add_box(
                   &key,
                   point(entry.boxes[i][0], entry.boxes[i][1]),
                   true),
               "library box fits canonical key");
    }
    for (int i = 0; i < entry.target_count; ++i) {
        expect(classic_runtime_plan_key_add_target(
                   &key,
                   point(entry.targets[i][0], entry.targets[i][1]),
                   false),
               "library target fits canonical key");
    }
    classic_runtime_plan_key_normalize(&key);
    return key;
}

void test_entries_round_trip() {
    expect(CLASSIC_COMPETITION_PLAN_LIBRARY_ENTRY_COUNT == 5,
           "library stores one start for each of five Classic geometries");
    const point retired_starts[] = {
        point(4, 1), point(4, 2), point(5, 1), point(5, 2)
    };
    for (int i = 0; i < CLASSIC_COMPETITION_PLAN_LIBRARY_ENTRY_COUNT; ++i) {
        const ClassicCompetitionPlanLibraryEntry& entry =
            classic_competition_plan_library[i];
        expect(entry.player == point(6, 2),
               "every preloaded route uses the approved zero-based car start");
        ClassicRuntimePlanKey key = key_for(entry);
        const ClassicCompetitionPlanLibraryEntry* found =
            classic_competition_plan_library_lookup(key);
        expect(found == &entry, "complete geometry/state selects exact route entry");
        expect((int)std::strlen(entry.path) == (int)entry.vehicle_distance,
               "stored distance equals executable cardinal path length");
        expect(route_completes_entry(entry),
               "stored route legally completes every box and target");
        for (const char* cursor = entry.path; *cursor != '\0'; ++cursor) {
            expect(*cursor == 'U' || *cursor == 'D' ||
                       *cursor == 'L' || *cursor == 'R',
                   "stored route contains only cardinal actions");
        }

        ClassicRuntimePlanKey changed_player = key;
        changed_player.player = point(0, 0);
        expect(classic_competition_plan_library_lookup(changed_player) == 0,
               "different car grid does not reuse a route");

        ClassicRuntimePlanKey changed_wall = key;
        changed_wall.wall_bits[0] ^= 0x01u;
        expect(classic_competition_plan_library_lookup(changed_wall) == 0,
               "different wall geometry does not reuse a route");

        for (int start = 0;
             start < (int)(sizeof(retired_starts) / sizeof(retired_starts[0]));
             ++start) {
            ClassicRuntimePlanKey retired_key = key;
            retired_key.player = retired_starts[start];
            expect(classic_competition_plan_library_lookup(retired_key) == 0,
                   "retired car start falls back to generic solving");
        }
    }
}
}

int main() {
    test_entries_round_trip();
    if (failures != 0) {
        std::printf("classic_competition_plan_library_test: FAIL (%d)\n", failures);
        return 1;
    }
    std::printf("classic_competition_plan_library_test: PASS\n");
    return 0;
}

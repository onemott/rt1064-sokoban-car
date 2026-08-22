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
    for (int i = 0; i < CLASSIC_COMPETITION_PLAN_LIBRARY_ENTRY_COUNT; ++i) {
        const ClassicCompetitionPlanLibraryEntry& entry =
            classic_competition_plan_library[i];
        ClassicRuntimePlanKey key = key_for(entry);
        const ClassicCompetitionPlanLibraryEntry* found =
            classic_competition_plan_library_lookup(key);
        expect(found == &entry, "complete geometry/state selects exact route entry");
        expect((int)std::strlen(entry.path) == (int)entry.vehicle_distance,
               "stored distance equals executable cardinal path length");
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

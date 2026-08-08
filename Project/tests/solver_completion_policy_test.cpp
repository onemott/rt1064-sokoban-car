#include <stdio.h>

#include "../CODE/solver_completion_policy.h"

namespace {

struct BoxSnap {
    bool active;
};

struct TargetSnap {
    bool consumed;
};

struct ReplayFrame {
    BoxSnap boxes[4];
    int box_count;
    TargetSnap targets[4];
    int target_count;
};

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

ReplayFrame empty_frame() {
    ReplayFrame frame = {};
    return frame;
}

void test_capture_must_be_complete() {
    ReplayFrame frame = empty_frame();
    expect(!solver_replay_solution_complete<ReplayFrame>(
               NULL, 0, false, false),
           "a solve without replay frames is not complete");
    expect(!solver_replay_solution_complete(
               &frame, 1, true, false),
           "a truncated replay is not proof of completion");
}

void test_classic_completion_uses_final_box_state() {
    ReplayFrame frames[2] = {};
    frames[0].box_count = 1;
    frames[0].boxes[0].active = true;
    frames[1].box_count = 1;
    frames[1].boxes[0].active = false;

    expect(solver_replay_solution_complete(
               frames, 2, false, false),
           "classic completion is derived from the final replay frame");

    frames[1].boxes[0].active = true;
    expect(!solver_replay_solution_complete(
               frames, 2, false, false),
           "an active final box keeps a classic replay incomplete");
}

void test_semantic_completion_requires_consumed_targets() {
    ReplayFrame frame = empty_frame();
    frame.box_count = 1;
    frame.boxes[0].active = false;
    frame.target_count = 1;
    frame.targets[0].consumed = false;

    expect(!solver_replay_solution_complete(
               &frame, 1, false, true),
           "inactive boxes do not hide an unconsumed semantic target");

    frame.targets[0].consumed = true;
    expect(solver_replay_solution_complete(
               &frame, 1, false, true),
           "inactive boxes and consumed targets complete a semantic replay");
}

void test_empty_legal_map_can_complete() {
    ReplayFrame frame = empty_frame();
    expect(solver_replay_solution_complete(
               &frame, 1, false, false),
           "a captured empty classic map is complete");
    expect(solver_replay_solution_complete(
               &frame, 1, false, true),
           "a captured empty semantic map is complete");
}

}  // namespace

int main() {
    test_capture_must_be_complete();
    test_classic_completion_uses_final_box_state();
    test_semantic_completion_requires_consumed_targets();
    test_empty_legal_map_can_complete();

    if (failures != 0) {
        printf("solver completion policy tests failed: %d\n", failures);
        return 1;
    }
    printf("solver completion policy tests passed\n");
    return 0;
}

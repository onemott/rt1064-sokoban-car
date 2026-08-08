#include "task_spanning_execution.h"

#include <cassert>

static TaskSpanMotion motion(TaskSpanMotionKind kind,
                             TaskSpanCell from,
                             TaskSpanCell to,
                             int object_identity = -1,
                             TaskSpanCell object_from = {-1, -1},
                             TaskSpanCell object_to = {-1, -1}) {
    TaskSpanMotion value = {};
    value.kind = kind;
    value.player_from = from;
    value.player_to = to;
    value.object_identity = object_identity;
    value.object_from = object_from;
    value.object_to = object_to;
    return value;
}

static void test_move_push_chain() {
    const TaskSpanMotion move = motion(
        TaskSpanMotionKind::MOVE, {2, 1}, {2, 2});
    const TaskSpanMotion push = motion(
        TaskSpanMotionKind::PUSH, {2, 2}, {2, 3}, 4, {2, 3}, {2, 4});
    const TaskSpanMotion move_after = motion(
        TaskSpanMotionKind::MOVE, {2, 3}, {2, 5});

    assert(task_span_can_continue_control_run(move, push, false));
    assert(task_span_can_continue_control_run(push, move_after, false));
}

static void test_push_requires_same_entity() {
    const TaskSpanMotion first = motion(
        TaskSpanMotionKind::PUSH, {4, 1}, {4, 2}, 7, {4, 2}, {4, 3});
    const TaskSpanMotion same_entity = motion(
        TaskSpanMotionKind::PUSH, {4, 2}, {4, 3}, 7, {4, 3}, {4, 4});
    const TaskSpanMotion other_entity = motion(
        TaskSpanMotionKind::PUSH, {4, 2}, {4, 3}, 9, {4, 3}, {4, 4});

    assert(task_span_can_continue_control_run(first, same_entity, false));
    assert(!task_span_can_continue_control_run(first, other_entity, false));
}

static void test_boundaries() {
    const TaskSpanMotion tail = motion(
        TaskSpanMotionKind::MOVE, {1, 1}, {1, 2});
    const TaskSpanMotion turn = motion(
        TaskSpanMotionKind::PUSH, {1, 2}, {2, 2}, 1, {2, 2}, {3, 2});
    const TaskSpanMotion explode = motion(
        TaskSpanMotionKind::EXPLODE, {1, 2}, {1, 3});

    assert(!task_span_can_continue_control_run(tail, turn, false));
    assert(!task_span_can_continue_control_run(tail, explode, false));
    assert(!task_span_can_continue_control_run(
        tail,
        motion(TaskSpanMotionKind::MOVE, {1, 2}, {1, 3}),
        true));
}

static void test_frame_policy() {
    assert(!task_span_should_emit_control_frame(false, false));
    assert(task_span_should_emit_control_frame(true, false));
    assert(task_span_should_emit_control_frame(false, true));
}

int main() {
    test_move_push_chain();
    test_push_requires_same_entity();
    test_boundaries();
    test_frame_policy();
    return 0;
}

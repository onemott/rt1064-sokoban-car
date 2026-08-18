#include "task_spanning_execution.h"

#include <cassert>

static TaskSpanMotion motion(TaskSpanMotionKind kind,
                             TaskSpanCell player_from,
                             TaskSpanCell player_to,
                             int object_identity = -1,
                             TaskSpanCell object_from = {-1, -1},
                             TaskSpanCell object_to = {-1, -1}) {
    TaskSpanMotion value = {};
    value.kind = kind;
    value.player_from = player_from;
    value.player_to = player_to;
    value.object_identity = object_identity;
    value.object_from = object_from;
    value.object_to = object_to;
    return value;
}

static void test_two_and_three_task_motion_chains() {
    const TaskSpanMotion move = motion(
        TaskSpanMotionKind::MOVE, {2, 1}, {2, 2});
    const TaskSpanMotion push = motion(
        TaskSpanMotionKind::PUSH, {2, 2}, {2, 3}, 4, {2, 3}, {2, 4});
    const TaskSpanMotion move_after = motion(
        TaskSpanMotionKind::MOVE, {2, 3}, {2, 5});

    const TaskSpanBoundaryDecision first =
        task_span_evaluate_boundary(move, push, false);
    const TaskSpanBoundaryDecision second =
        task_span_evaluate_boundary(push, move_after, false);
    assert(first.append_allowed && first.physical_merge);
    assert(second.append_allowed && second.physical_merge);
    assert(first.reason == TaskSpanBoundaryReason::NONE);
    assert(second.reason == TaskSpanBoundaryReason::NONE);

    TaskSpanChainStats stats = {1, 0, 0};
    assert(task_span_record_boundary(&stats, first));
    assert(task_span_record_boundary(&stats, second));
    assert(stats.task_count == 3);
    assert(stats.physical_merge_count == 2);
    assert(stats.boundary_split_count == 0);
}

static void test_continuous_push_requires_same_physical_entity() {
    const TaskSpanMotion first = motion(
        TaskSpanMotionKind::PUSH, {4, 1}, {4, 2}, 7, {4, 2}, {4, 3});
    const TaskSpanMotion same_entity = motion(
        TaskSpanMotionKind::PUSH, {4, 2}, {4, 3}, 7, {4, 3}, {4, 4});
    const TaskSpanMotion duplicate_id_other_entity = motion(
        TaskSpanMotionKind::PUSH, {4, 2}, {4, 3}, 9, {4, 3}, {4, 4});

    assert(task_span_evaluate_boundary(first, same_entity, false).physical_merge);
    const TaskSpanBoundaryDecision rejected =
        task_span_evaluate_boundary(first, duplicate_id_other_entity, false);
    assert(!rejected.append_allowed);
    assert(!rejected.physical_merge);
    assert(rejected.reason == TaskSpanBoundaryReason::PHYSICAL_ENTITY);
}

static void test_direction_geometry_and_hard_boundaries() {
    const TaskSpanMotion tail = motion(
        TaskSpanMotionKind::MOVE, {1, 1}, {1, 2});
    const TaskSpanMotion turn = motion(
        TaskSpanMotionKind::PUSH, {1, 2}, {2, 2}, 1, {2, 2}, {3, 2});
    const TaskSpanMotion gap = motion(
        TaskSpanMotionKind::MOVE, {1, 3}, {1, 4});
    const TaskSpanMotion straight = motion(
        TaskSpanMotionKind::PUSH, {1, 2}, {1, 3}, 1, {1, 3}, {1, 4});

    const TaskSpanBoundaryDecision turned =
        task_span_evaluate_boundary(tail, turn, false);
    assert(turned.append_allowed);
    assert(!turned.physical_merge);
    assert(turned.reason == TaskSpanBoundaryReason::DIRECTION);
    assert(task_span_evaluate_boundary(tail, gap, false).reason ==
           TaskSpanBoundaryReason::GEOMETRY);

    const TaskSpanBoundaryDecision observation =
        task_span_evaluate_boundary(tail, straight, true);
    assert(observation.append_allowed);
    assert(!observation.physical_merge);
    assert(observation.reason == TaskSpanBoundaryReason::HARD_BOUNDARY);

    TaskSpanChainStats stats = {1, 0, 0};
    assert(task_span_record_boundary(&stats, turned));
    assert(task_span_record_boundary(&stats, observation));
    assert(stats.task_count == 3);
    assert(stats.physical_merge_count == 0);
    assert(stats.boundary_split_count == 2);
}

static void test_control_run_merges_all_same_direction_move_push_actions() {
    const TaskSpanMotion actions[] = {
        motion(TaskSpanMotionKind::MOVE, {2, 1}, {2, 2}),
        motion(TaskSpanMotionKind::MOVE, {2, 2}, {2, 3}),
        motion(TaskSpanMotionKind::PUSH, {2, 3}, {2, 4},
               5, {2, 4}, {2, 5}),
        motion(TaskSpanMotionKind::PUSH, {2, 4}, {2, 5},
               5, {2, 5}, {2, 6}),
    };

    for (int i = 0; i < 3; ++i) {
        assert(task_span_can_continue_control_run(actions[i],
                                                  actions[i + 1],
                                                  false));
    }

    // A cell that could be used for recognition does not split a run unless
    // recognition actually occurs there.
    assert(task_span_can_continue_control_run(actions[1], actions[2], false));
    assert(!task_span_can_continue_control_run(actions[1], actions[2], true));

    const TaskSpanMotion turn = motion(
        TaskSpanMotionKind::MOVE, {2, 3}, {3, 3});
    const TaskSpanMotion explode = motion(
        TaskSpanMotionKind::EXPLODE, {2, 3}, {2, 4});
    assert(!task_span_can_continue_control_run(actions[1], turn, false));
    assert(!task_span_can_continue_control_run(actions[1], explode, false));
}

static void test_control_frames_follow_motor_runs_not_logical_tasks() {
    assert(!task_span_should_emit_control_frame(false, false, false));
    assert(task_span_should_emit_control_frame(true, false, false));

    // A completed PUSH followed only by same-run MOVE actions is one replay
    // operation. The logical delivery is still committed before the MOVE.
    assert(!task_span_should_emit_control_frame(false, true, false));

    // Preserve a frame when another state-changing action remains in the run,
    // otherwise two independently moved objects would share one replay delta.
    assert(task_span_should_emit_control_frame(false, true, true));
}

static void test_merged_run_keeps_the_strongest_control_kind() {
    assert(task_span_strongest_control_kind(TaskSpanMotionKind::MOVE,
                                            TaskSpanMotionKind::PUSH) ==
           TaskSpanMotionKind::PUSH);
    assert(task_span_strongest_control_kind(TaskSpanMotionKind::PUSH,
                                            TaskSpanMotionKind::MOVE) ==
           TaskSpanMotionKind::PUSH);
    assert(task_span_strongest_control_kind(TaskSpanMotionKind::PUSH,
                                            TaskSpanMotionKind::EXPLODE) ==
           TaskSpanMotionKind::EXPLODE);
}

static void test_topology_and_failure_boundaries_stop_the_chain() {
    const TaskSpanMotion move = motion(
        TaskSpanMotionKind::MOVE, {5, 1}, {5, 2});
    const TaskSpanMotion explode = motion(
        TaskSpanMotionKind::EXPLODE, {5, 2}, {5, 3}, 2, {5, 3}, {5, 4});

    const TaskSpanBoundaryDecision topology =
        task_span_evaluate_boundary(move, explode, false);
    assert(!topology.append_allowed);
    assert(!topology.physical_merge);
    assert(topology.reason == TaskSpanBoundaryReason::TOPOLOGY_CHANGE);

    TaskSpanChainStats stats = {1, 0, 0};
    assert(!task_span_record_boundary(&stats, topology));
    assert(!task_span_record_boundary(
        &stats,
        {false, false, TaskSpanBoundaryReason::RETRY_OR_FAILURE}));
    assert(stats.task_count == 1);
    assert(stats.physical_merge_count == 0);
    assert(stats.boundary_split_count == 0);
}

static void test_protected_waypoints_split_without_becoming_walls() {
    const TaskSpanCell protected_cells[] = {{3, 3}, {6, 6}};
    assert(task_span_cell_is_protected({3, 3}, protected_cells, 2));
    assert(task_span_segment_crosses_protected(
        {3, 1}, {3, 5}, protected_cells, 2));
    assert(!task_span_segment_crosses_protected(
        {2, 1}, {2, 5}, protected_cells, 2));

    // A protected waypoint remains traversable: it splits a segment but is not
    // classified as an obstacle by this API.
    assert(task_span_cell_is_between({3, 1}, {3, 5}, {3, 3}));
}

static void test_only_the_actual_observation_endpoint_splits_a_route() {
    const TaskSpanCell actual_endpoint = {5, 10};
    assert(task_span_observation_boundary_matches(
        {5, 10}, true, actual_endpoint));
    assert(!task_span_observation_boundary_matches(
        {5, 7}, true, actual_endpoint));
    assert(!task_span_observation_boundary_matches(
        {5, 10}, false, actual_endpoint));
}

static void test_delivery_commits_before_later_task_reuses_target_cell() {
    assert(task_span_should_commit_delivery(
        true,
        true,
        true));
    assert(task_span_should_commit_delivery(
        true,
        false,
        true));
    assert(!task_span_should_commit_delivery(
        false,
        true,
        false));
}

static void test_large_classic_chain_falls_back_without_stopping() {
    TaskSpanChainStats stats = {1, 0, 0};
    const TaskSpanBoundaryDecision append = {
        true, true, TaskSpanBoundaryReason::NONE
    };

    for (int remaining = 5; remaining > 0; --remaining) {
        const TaskSpanSuccessorStrategy strategy =
            task_span_successor_strategy(remaining, 3);
        if (remaining > 3) {
            assert(strategy == TaskSpanSuccessorStrategy::GENERAL);
        } else {
            assert(strategy == TaskSpanSuccessorStrategy::EXACT);
        }
        assert(task_span_record_boundary(&stats, append));
    }

    assert(stats.task_count == 6);
    assert(stats.physical_merge_count == 5);
}

static void test_manual_mode_disables_task_spanning() {
    assert(task_span_extension_allowed(false));
    assert(!task_span_extension_allowed(true));
}

int main() {
    test_two_and_three_task_motion_chains();
    test_continuous_push_requires_same_physical_entity();
    test_direction_geometry_and_hard_boundaries();
    test_control_run_merges_all_same_direction_move_push_actions();
    test_control_frames_follow_motor_runs_not_logical_tasks();
    test_merged_run_keeps_the_strongest_control_kind();
    test_topology_and_failure_boundaries_stop_the_chain();
    test_protected_waypoints_split_without_becoming_walls();
    test_only_the_actual_observation_endpoint_splits_a_route();
    test_delivery_commits_before_later_task_reuses_target_cell();
    test_large_classic_chain_falls_back_without_stopping();
    test_manual_mode_disables_task_spanning();
    return 0;
}

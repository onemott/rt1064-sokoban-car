import hashlib
import math
import json
import re
import tempfile
import unittest
from pathlib import Path

from scripts import sdbg_capture
from scripts import verify_fast_solve


def make_record(index, elapsed_ms, frames, moves, ai_sha256, distance):
    return {
        "index": index,
        "load_ok": True,
        "mode_ok": True,
        "solve_ended": True,
        "info_ok": True,
        "ai_ok": True,
        "ai_canonical_ok": True,
        "ai_sha256": ai_sha256,
        "solved": "YES",
        "active_boxes_final": 0,
        "elapsed_ms": elapsed_ms,
        "frames": frames,
        "moves": moves,
        "abnormal_markers": [],
        "car_box_overlap_count": 0,
        "vehicle_grid_distance": distance,
        "vehicle_grid_distance_source": "solver_plan_v2",
        "map_dimensions": {"rows": 12, "cols": 16},
        "replay_invariant_violations": [],
        "ai_map_index": index,
    }


def passing_records():
    return [
        make_record(101, 120, 42, 41, "A" * 64, 55),
        make_record(101, 115, 42, 41, "A" * 64, 55),
        make_record(205, 1050, 72, 71, "B" * 64, 103),
        make_record(307, 450, 64, 63, "C" * 64, 130),
    ]


def reference_metadata(
    *, mode="Semantic", blast_radius=1, config_sha256="C" * 64
):
    return {
        "schema": verify_fast_solve.REFERENCE_SCHEMA,
        "map_registry_sha256": "B" * 64,
        "map_count": 47,
        "map_digests": {str(index): f"{index + 1:064x}" for index in range(47)},
        "mode": mode,
        "blast_radius": blast_radius,
        "solver_commit": "commit-under-test",
        "solver_tree": "tree-under-test",
        "config_sha256": config_sha256,
        "axf_sha256": "A" * 64,
    }


def make_ai_replay(box_token, car_from=(2, 2), car_to=(2, 3)):
    return (
        "[SDBG_AI] schema=v1 coords=g0(row,col) map=1:map_1 solved=1 "
        "solving=0 frames=1 moves=0 idx=0 truncated=0\n"
        "[SDBG_AI] step=0/0 action=INIT obj=- move=S0 "
        f"car=({car_from[0]},{car_from[1]})->({car_to[0]},{car_to[1]}) "
        "obj_move=none delivered=0 delta=none "
        f"boxes={box_token} bombs=none targets=none status=\"\"\n"
    )


def make_ai_trace(frames, *, solved=1, truncated=0, declared_frames=None):
    frame_count = len(frames) if declared_frames is None else declared_frames
    lines = [
        "[SDBG_AI] schema=v1 coords=g0(row,col) map=17:generated "
        f"solved={solved} solving=0 frames={frame_count} "
        f"moves={max(0, frame_count - 1)} idx=0 truncated={truncated}"
    ]
    total = max(0, frame_count - 1)
    for step, frame in enumerate(frames):
        actual_step = frame.get("step", step)
        actual_total = frame.get("total", total)
        car_from = frame.get("car_from", (3, 3))
        car_to = frame.get("car_to", car_from)
        lines.append(
            f"[SDBG_AI] step={actual_step}/{actual_total} "
            f"action={frame.get('action', 'WAIT')} "
            f"obj={frame.get('obj', '-')} move={frame.get('move', 'S0')} "
            f"car=({car_from[0]},{car_from[1]})->({car_to[0]},{car_to[1]}) "
            f"obj_move={frame.get('obj_move', 'none')} delivered=0 "
            f"delta={frame.get('delta', 'none')} "
            f"boxes={frame.get('boxes', 'none')} "
            f"bombs={frame.get('bombs', 'none')} "
            f"targets={frame.get('targets', 'none')} status=\"\""
        )
    return "\n".join(lines)


def write_json(directory, name, data):
    path = Path(directory, name)
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def extract_braced_block_after(source, marker, start=0):
    marker_pos = source.index(marker, start)
    open_pos = source.index("{", marker_pos)
    depth = 0
    for pos in range(open_pos, len(source)):
        if source[pos] == "{":
            depth += 1
        elif source[pos] == "}":
            depth -= 1
            if depth == 0:
                return source[open_pos + 1 : pos], pos + 1
    raise AssertionError(f"unterminated block after {marker!r}")


def extract_cpp_function(source, signature):
    start = source.index(signature)
    _, end = extract_braced_block_after(source, signature)
    return source[start:end]


class CaptureTests(unittest.TestCase):
    def test_v3_map_registry_is_nonempty_and_uniquely_indexed(self):
        source = Path("Project/CODE/maps.h")
        verifier_metadata = verify_fast_solve.map_registry_metadata(source)
        capture_metadata = sdbg_capture.map_registry_metadata(source)
        self.assertEqual(verifier_metadata, capture_metadata)
        map_count = verifier_metadata["map_count"]
        self.assertGreater(map_count, 0)
        map_ids = [int(map_id) for map_id in verifier_metadata["map_digests"]]
        self.assertEqual(len(map_ids), map_count)
        self.assertEqual(len(set(map_ids)), map_count)
        self.assertTrue(all(map_id >= 0 for map_id in map_ids))
        for digest in verifier_metadata["map_digests"].values():
            self.assertRegex(digest, r"^[0-9A-F]{64}$")

    def test_exposes_generic_vehicle_distance_metric(self):
        self.assertTrue(hasattr(sdbg_capture, "total_vehicle_grid_distance"))

    def test_vehicle_distance_uses_grid_travel_not_frame_count(self):
        lines = [
            "[SDBG_AI] step=1/3 action=MOVE obj=- move=R3 "
            "car=(1,1)->(1,4) boxes=none bombs=none targets=none",
            "[SDBG_AI] step=2/3 action=MOVE obj=- move=D2 "
            "car=(1,4)->(3,4) boxes=none bombs=none targets=none",
            "[SDBG_AI] step=3/3 action=WAIT obj=- move=S0 "
            "car=(3,4)->(3,4) boxes=none bombs=none targets=none",
        ]
        self.assertEqual(sdbg_capture.total_vehicle_grid_distance(lines), 5)

    def test_v2_solver_distance_is_authoritative_over_frame_endpoints(self):
        replay = (
            "[SDBG_AI] schema=v2 coords=g0(row,col) map=37:generated solved=1 "
            "solving=0 frames=2 moves=1 idx=1 truncated=0 "
            "planned_grid_distance=8\n"
            "[SDBG_AI] step=0/1 action=INIT obj=- move=S0 "
            "car=(1,1)->(1,1) boxes=none bombs=none targets=none status=\"\"\n"
            "[SDBG_AI] step=1/1 action=MOVE obj=- move=R1 "
            "car=(1,1)->(1,2) boxes=none bombs=none targets=none status=\"\"\n"
        )

        canonical = sdbg_capture.canonicalize_ai_replay(replay)

        self.assertTrue(sdbg_capture.canonical_ai_is_complete(canonical))
        self.assertIn("schema=v2", canonical.splitlines()[0])
        self.assertIn("planned_grid_distance=8", canonical.splitlines()[0])
        self.assertEqual(
            sdbg_capture.total_vehicle_grid_distance(canonical.splitlines()), 8
        )

    def test_firmware_replay_commits_cumulative_plan_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        solver_debug = Path("Project/CODE/solver_debug.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertRegex(
            header,
            r"struct\s+SolverReplayFrame\s*\{[^}]*uint32_t\s+planned_grid_distance",
        )
        self.assertIn("uint32_t committed_grid_distance_total;", header)
        self.assertIn("committed_grid_distance_total = 0;", source)
        self.assertIn(
            "frame.planned_grid_distance = committed_grid_distance_total;", source
        )
        self.assertIn("committed_grid_distance_total +=", source)
        self.assertIn("[SDBG_AI] schema=v2", solver_debug)
        self.assertIn("planned_grid_distance=%u", solver_debug)
        self.assertIn("solver->dry_run_mode_override = solver->game_mode;", solver_debug)
        self.assertIn("dry_run_mode_override = -1;", source)
        self.assertIn("selected_mode = dry_run_mode_override;", source)
        self.assertRegex(
            source,
            r"planning_state_transaction\.assign\s*\(\s*"
            r"simulation\s*,\s*&game_mode\s*,\s*selected_mode\s*\)",
        )

    def test_firmware_v2_header_fits_the_rt_kprintf_line_buffer(self):
        solver_debug = Path("Project/CODE/solver_debug.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = re.search(
            r'rt_kprintf\("([^"\n]*\[SDBG_AI\] schema=v2[^"\n]*)"',
            solver_debug,
        )
        self.assertIsNotNone(header)
        wire_format = header.group(1)
        self.assertLess(len(wire_format), 120)
        self.assertNotIn("coords=", wire_format)
        self.assertNotIn("solving=", wire_format)
        self.assertNotIn("idx=", wire_format)

    def test_complete_replay_requires_solved_untruncated_contiguous_steps(self):
        valid = make_ai_trace([{"action": "INIT"}, {"action": "MOVE"}])
        self.assertTrue(sdbg_capture.canonical_ai_is_complete(
            sdbg_capture.canonicalize_ai_replay(valid)
        ))

        invalid = (
            make_ai_trace([{"action": "INIT"}], solved=0),
            make_ai_trace([{"action": "INIT"}], truncated=1),
            make_ai_trace(
                [{"action": "INIT", "step": 0}, {"action": "MOVE", "step": 2}]
            ),
            make_ai_trace([{"action": "INIT", "total": 7}]),
            make_ai_trace([{"action": "INIT"}], declared_frames=2),
        )
        for replay in invalid:
            with self.subTest(replay=replay.splitlines()[0]):
                self.assertFalse(sdbg_capture.canonical_ai_is_complete(
                    sdbg_capture.canonicalize_ai_replay(replay)
                ))

    def test_official_header_disables_sdbg_by_default(self):
        maps_header = Path("Project/CODE/maps.h").read_text(
            encoding="utf-8", errors="replace"
        )
        match = re.search(r"^#define\s+SDBG_ENABLED\s+(\d+)", maps_header, re.M)
        self.assertIsNotNone(match)
        self.assertEqual(match.group(1), "0")

    def test_sdbg_dry_run_never_projects_live_motion_pose(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        init_start = source.index("// --- Initial Position Check ---")
        init_end = source.index('stage_done("init");', init_start)
        init = source[init_start:init_end]

        dry_block, dry_end = extract_braced_block_after(init, "if (dry_run)")
        live_block, _ = extract_braced_block_after(init, "else", dry_end)

        self.assertNotIn("motion_pose_project_grid", dry_block)
        self.assertIn("verify_position_with_openmv", live_block)
        self.assertRegex(
            init,
            r"pose_project_ok\s*=\s*dry_run\s*\?\s*0\s*:\s*"
            r"motion_pose_project_grid\s*\(",
        )
        self.assertEqual(init.count("motion_pose_project_grid"), 1)
        self.assertLess(
            init.index("verify_position_with_openmv"),
            init.index("motion_pose_project_grid"),
        )

    def test_solver_planner_has_no_map_or_semantic_id_priority(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        self.assertNotRegex(code_without_comments, r"\bmap_\d+\b")
        self.assertNotRegex(code_without_comments, r"\bmap_idx\s*==\s*\d+")
        self.assertNotRegex(
            code_without_comments,
            r"(?:boxes|targets)\[[^\]]+\]\.id\s*(?:>=|>)",
        )
        self.assertNotIn("qsort(", code_without_comments)
        self.assertNotIn("phase0_observed_box_idx", code_without_comments)
        self.assertNotIn("task_has_ambiguous_slots", code_without_comments)
        interleaved = re.search(
            r"SemanticProgressOutcome\s+"
            r"SemanticSolver::semantic_try_interleaved_progress\s*\(.*?\n\}",
            code_without_comments,
            re.S,
        )
        self.assertIsNotNone(interleaved)
        self.assertNotIn("focus_box_index", interleaved.group(0))
        self.assertNotIn("focus_target_index", interleaved.group(0))
        for function_name in (
            "semantic_select_uncertain_box_prefix",
            "semantic_execute_uncertain_box_prefix",
        ):
            uncertain_prefix = re.search(
                rf"bool\s+SemanticSolver::{function_name}\s*\(.*?\n\}}",
                code_without_comments,
                re.S,
            )
            self.assertIsNotNone(uncertain_prefix)
            self.assertNotIn("focus_box_index", uncertain_prefix.group(0))
            self.assertNotIn("focus_target_index", uncertain_prefix.group(0))
        self.assertNotIn("old_mapping_box", code_without_comments)
        self.assertNotIn("old_mapping_target", code_without_comments)
        self.assertNotIn("SemanticMappingEntry old_mapping[MAX_BOXES]", code_without_comments)
        self.assertIn("SolverMappingDelta::Scope", code_without_comments)
        self.assertIn("capture_mapping_simulation(mapping_scope)", code_without_comments)

        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        self.assertRegex(
            header,
            r"struct\s+SemanticMappingEntry\s*\{[^}]*box_index[^}]*target_index",
        )
        self.assertNotIn("SEMANTIC_PREFIX_BOX_CAND_LIMIT", header)
        self.assertNotIn("SEMANTIC_PREFIX_TARGET_CAND_LIMIT", header)

    def test_grid_route_search_ranks_distance_before_turn_count(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        bfs_path = re.search(
            r"SimpleVector<point>\s+SemanticSolver::bfs_path\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(bfs_path)
        self.assertIn("route_distance_better", bfs_path.group(0))
        self.assertNotIn("walk_metric_cost", bfs_path.group(0))

    def test_observation_retry_exhaustion_does_not_starve_other_candidates(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        planner = re.search(
            r"bool\s+SemanticSolver::plan_next_semantic_observation\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        current = re.search(
            r"bool\s+SemanticSolver::semantic_find_current_observation\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        enroute = re.search(
            r"bool\s+SemanticSolver::semantic_find_enroute_observation\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        self.assertIsNotNone(planner)
        self.assertIsNotNone(current)
        self.assertIsNotNone(enroute)

        # Exhausted entries are filtered before ranking in every selector.  A
        # failed object therefore cannot be selected repeatedly while another
        # object still has retry budget.
        self.assertIn(
            "!semantic_observation_retry_exhausted(true, i)", planner.group(0)
        )
        self.assertIn(
            "!semantic_observation_retry_exhausted(false, i)", planner.group(0)
        )
        self.assertIn(
            "semantic_observation_retry_exhausted(true, b)", current.group(0)
        )
        self.assertIn(
            "semantic_observation_retry_exhausted(false, t)", current.group(0)
        )
        self.assertIn(
            "semantic_observation_retry_exhausted(true, b)", enroute.group(0)
        )
        self.assertIn(
            "semantic_observation_retry_exhausted(false, t)", enroute.group(0)
        )
        self.assertIn(
            "if (semantic_observation_retry_exhausted(is_box, target_idx))",
            source,
        )

    def test_semantic_closure_keeps_inference_distinct_from_camera_verification(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )

        for forbidden in (
            "prepare_dry_run_identification",
            "skip_inference",
            "synthetic_box_real_id",
            "synthetic_target_real_id",
        ):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, header)
                self.assertNotIn(forbidden, source)

        self.assertGreaterEqual(header.count("bool inferred;"), 2)
        self.assertIn("apply_semantic_closure_inference", header)
        self.assertIn("mark_semantic_closure_inference", header)
        self.assertIn("semantic_verified_counts_closed", source)
        self.assertIn("reopen_semantic_closure_conflicts", source)
        self.assertIn(
            "frame.boxes[i].verified = "
            "boxes[i].verified && !boxes[i].inferred;",
            source,
        )
        self.assertIn(
            "frame.targets[i].verified = "
            "targets[i].verified && !targets[i].inferred;",
            source,
        )

        camera_accept = re.search(
            r"bool\s+SemanticSolver::mark_semantic_observation_success"
            r"\s*\(.*?^\}",
            source,
            re.S | re.M,
        )
        inferred_accept = re.search(
            r"bool\s+SemanticSolver::mark_semantic_closure_inference"
            r"\s*\(.*?^\}",
            source,
            re.S | re.M,
        )
        self.assertIsNotNone(camera_accept)
        self.assertIsNotNone(inferred_accept)
        self.assertIn("semantic_observation_pose_is_valid", camera_accept.group(0))
        self.assertIn(".inferred, false", camera_accept.group(0))
        self.assertNotIn("semantic_observation_pose_is_valid", inferred_accept.group(0))
        self.assertIn(".inferred = true", inferred_accept.group(0))

    def test_semantic_closure_only_applies_unique_multiset_differences(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        closure = re.search(
            r"bool\s+SemanticSolver::apply_semantic_closure_inference"
            r"\s*\(.*?^\}",
            source,
            re.S | re.M,
        )

        self.assertIsNotNone(closure)
        body = closure.group(0)
        self.assertIn("confirmed_total == active_box_count", body)
        self.assertIn("unverified_targets == 0", body)
        self.assertIn("unverified_boxes == 0", body)
        self.assertIn("missing_slots == 1", body)
        self.assertIn("mark_semantic_closure_inference", body)
        self.assertNotIn("synth_slot", body)
        self.assertNotIn("used_slot", body)
        self.assertNotIn("residual pair", body.lower())

    def test_semantic_closure_runs_after_each_camera_acceptance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        phase1 = re.search(
            r"if\s*\(game_mode\s*!=\s*0\)\s*\{.*?"
            r"stage_done\(\(game_mode\s*!=\s*0\)\s*\?\s*\"phase1\"",
            source,
            re.S,
        )

        self.assertIsNotNone(phase1)
        camera_accept = phase1.group(0).find("mark_semantic_observation_success")
        closure_apply = phase1.group(0).find(
            "apply_semantic_closure_inference", camera_accept
        )
        replay_capture = phase1.group(0).find("capture_replay_frame", camera_accept)
        self.assertGreaterEqual(camera_accept, 0)
        self.assertGreater(closure_apply, camera_accept)
        self.assertGreater(replay_capture, closure_apply)

    def test_every_semantic_id_acceptance_requires_a_legal_observation_pose(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        guard = re.search(
            r"bool\s+SemanticSolver::semantic_observation_pose_is_valid"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        accept = re.search(
            r"bool\s+SemanticSolver::mark_semantic_observation_success"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(guard)
        guard_body = guard.group(0)
        self.assertIn("player == observe_pos", guard_body)
        self.assertRegex(
            guard_body,
            r"abs\s*\(player\.x\s*-\s*object_pos\.x\s*\)\s*\+\s*"
            r"abs\s*\(player\.y\s*-\s*object_pos\.y\s*\)\s*==\s*1",
        )

        self.assertRegex(
            header,
            r"bool\s+mark_semantic_observation_success\s*\(bool\s+is_box,\s*"
            r"int\s+index,\s*char\s+real_id,\s*point\s+observe_pos,\s*"
            r"bool\s+real_state_commit\s*=\s*true\s*\);",
        )
        self.assertIsNotNone(accept)
        self.assertIn(
            "semantic_observation_pose_is_valid(observe_pos, object_pos)",
            accept.group(0),
        )

        for required_guard in (
            "semantic_observation_pose_is_valid(observe_pos, object_pos)",
            "semantic_observation_pose_is_valid(best_neighbor, nearest_box)",
            "semantic_observation_pose_is_valid(plan.observe_pos, target_pos)",
        ):
            with self.subTest(required_guard=required_guard):
                self.assertGreaterEqual(source.count(required_guard), 1)

    def test_phase2_progress_is_only_a_fallback_for_incomplete_full_routes(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_phase2_box_task\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(selector)
        body = selector.group(0)
        self.assertRegex(
            body,
            r"(?s)if\s*\(\s*\(\s*!chosen\.valid\s*\|\|\s*"
            r"!chosen\.sequence_feasible\s*\)\s*&&.*?"
            r"semantic_build_improving_box_progress",
        )

    def test_progress_fallback_builds_a_maximal_safe_same_direction_push_run(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        progress = re.search(
            r"bool\s+SemanticSolver::semantic_build_improving_box_progress"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(progress)
        body = progress.group(0)
        self.assertIn("while (true)", body)
        self.assertIn("path.push_back(push);", body)
        self.assertIn("semantic_box_prefix_preserves_known_reachability", body)
        self.assertIn("point next(run_box.x + dr4[k], run_box.y + dc4[k])", body)

    def test_optional_phase1_bombs_strictly_beat_reachable_observation_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        policy = Path("Project/CODE/semantic_phase1_policy.h").read_text(
            encoding="utf-8", errors="replace"
        )
        gate = re.search(
            r"inline\s+bool\s+semantic_action_precedes_observation"
            r"\s*\(.*?^\}",
            policy,
            re.S | re.M,
        )
        self.assertIsNotNone(gate)
        self.assertIn("semantic_select_phase1_action(actions)", gate.group(0))
        self.assertIn("SemanticActionKind::BOMB_OPTIONAL", source)
        self.assertIn("semantic_action_precedes_observation(", source)
        self.assertIn("semantic_competing_action_distance_gate(", policy)
        self.assertIn("semantic_select_phase1_observe_push(", policy)

    def test_observation_bomb_cost_reduction_compares_vehicle_distance_units(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        arbitration = re.search(
            r"bool\s+SemanticSolver::select_observation_bomb_candidate"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(arbitration)
        body = arbitration.group(0)
        self.assertIn("semantic_vehicle_net_gain(baseline_suffix_cost", body)
        self.assertIn("blocked_after_observation_cost", body)
        self.assertIn("semantic_observation_bomb_candidate_admissible", body)
        self.assertNotIn("score_plan_actions(wall_bomb_res.path)", body)
        self.assertRegex(body, r"if\s*\(\s*saving\s*<=\s*0\s*\)\s*continue")
        self.assertNotRegex(body, r"saving\s*<\s*[1-9]")

    def test_phase1_box_dependency_cannot_bypass_observation_distance_score(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        interleave = re.search(
            r"SemanticProgressOutcome\s+"
            r"SemanticSolver::semantic_try_interleaved_progress"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(interleave)
        body = interleave.group(0)
        self.assertIn("optional_bomb_distance_limit", body)
        self.assertRegex(
            body,
            r"semantic_preid_run_loop\s*\(\s*&global_preid_action\s*,\s*"
            r"optional_bomb_distance_limit\s*\)",
        )
        self.assertRegex(
            body,
            r"execute_bomb_task\s*\([^;]*optional_bomb_distance_limit",
        )
        self.assertNotRegex(
            body,
            r"proven_preid_dependency\s*\?\s*CLASSIC_INF_COST\s*:\s*"
            r"next_observation_distance",
        )

    def test_completed_identification_drains_the_shared_ready_action_loop(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        interleave = re.search(
            r"SemanticProgressOutcome\s+"
            r"SemanticSolver::semantic_try_interleaved_progress"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        phase1 = re.search(
            r"if\s*\(game_mode\s*!=\s*0\)\s*\{.*?"
            r"stage_done\(\(game_mode\s*!=\s*0\)\s*\?\s*\"phase1\"",
            code_without_comments,
            re.S,
        )

        self.assertIsNotNone(interleave)
        self.assertIsNotNone(phase1)
        self.assertIn("SemanticProgressOutcome::", interleave.group(0))

        no_plan = re.search(
            r"if\s*\(\s*!plan_next_semantic_observation.*?"
            r"PRINT_MSG\(\"All verified!",
            phase1.group(0),
            re.S,
        )
        self.assertIsNotNone(no_plan)
        self.assertIn("select_phase2_ready_action", no_plan.group(0))
        self.assertIn("execute_semantic_ready_action", no_plan.group(0))
        self.assertIn('"phase1-drain"', no_plan.group(0))

    def test_phase2_boxes_and_bombs_enter_one_ready_arbitration(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        phase2 = re.search(
            r"bool\s+phase2_stuck\s*=\s*false\s*;.*?"
            r"while\s*\(\s*!pending_tasks\.empty\(\)\s*\)\s*\{.*?"
            r"for\s*\(\s*int\s+i\s*=\s*0\s*;\s*i\s*<\s*tasks\.size",
            code_without_comments,
            re.S,
        )

        self.assertIsNotNone(phase2)
        body = phase2.group(0)
        self.assertNotIn(
            'semantic_try_interleaved_progress("phase2-bomb"', body
        )
        self.assertNotIn(
            "semantic_try_scored_residual_bomb_gain(CLASSIC_INF_COST)", body
        )
        self.assertIn("SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);", body)
        self.assertIn("select_phase2_ready_action", body)
        self.assertLess(
            body.index("SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);"),
            body.index("select_phase2_ready_action"),
        )
        self.assertRegex(
            header,
            r"struct\s+Phase2ReadyAction\s*\{[^}]*SemanticActionKind\s+kind",
        )
        scheduler = Path("Project/CODE/semantic_action_scheduler.h").read_text(
            encoding="utf-8", errors="replace"
        )
        self.assertRegex(
            scheduler,
            r"enum\s+class\s+SemanticActionKind[^\{]*\{[^}]*"
            r"PUSH_BOX[^}]*BOMB_REQUIRED[^}]*BOMB_OPTIONAL",
        )

    def test_phase2_ready_arbitration_uses_dependencies_not_type_priority(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_phase2_ready_action\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(selector)
        body = selector.group(0)
        self.assertIn("dependency_mask", body)
        self.assertIn("affected_mask", body)
        self.assertIn("int one_bomb[1]", body)
        self.assertIn("BombRouteObjective::DISTANCE_FIRST", body)
        self.assertIn("semantic_vehicle_total(", body)
        self.assertIn("semantic_action_rank_better", body)
        self.assertIn("SemanticActionKind::PUSH_BOX", body)
        self.assertIn("semantic_classify_bomb_action", body)
        self.assertNotIn("priority >= 5500", body)
        self.assertNotIn("task.priority", body)
        self.assertNotRegex(body, r"affected.*(?:bonus|boost|priority)")
        self.assertRegex(
            header,
            r"SemanticProgressOutcome\s+semantic_try_interleaved_progress"
            r"\s*\([^;]*bool\s+allow_closed_bomb_progress\s*=\s*false",
        )

    def test_phase2_bomb_candidates_include_effective_blast_centers(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_phase2_ready_action\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(selector)
        body = selector.group(0)
        self.assertIn("add_effective_blast_centers", body)
        self.assertIn("blast_removes_required_wall", body)
        self.assertRegex(
            body,
            r"required_wall\.x\s*-\s*BOMB_BLAST_RADIUS[\s\S]*?"
            r"required_wall\.x\s*\+\s*BOMB_BLAST_RADIUS",
        )
        self.assertRegex(
            body,
            r"required_wall\.y\s*-\s*BOMB_BLAST_RADIUS[\s\S]*?"
            r"required_wall\.y\s*\+\s*BOMB_BLAST_RADIUS",
        )

    def test_phase2_prices_unaffected_box_before_selected_bomb(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_phase2_ready_action\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(selector)
        body = selector.group(0)
        self.assertIn("best_box_before_selected_bomb", body)
        self.assertRegex(
            body,
            r"semantic_related_bomb_precedes_action\s*\(\s*"
            r"selected_bomb\.kind\s*,\s*"
            r"selected_bomb\.affected_mask\s*,\s*pi\s*\)",
        )
        self.assertRegex(
            body,
            r"box_distance\s*\+\s*deferred_route\.route_distance\s*\+\s*"
            r"deferred_tail",
        )
        self.assertIn("action_better(box_first, *selected)", body)

    def test_phase2_allows_sequence_level_bomb_savings(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_phase2_ready_action\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(selector)
        body = selector.group(0)
        self.assertNotRegex(
            body,
            r"if\s*\(\s*affected_mask\s*!=\s*0\s*&&\s*"
            r"after_total\s*<\s*CLASSIC_INF_COST",
        )
        self.assertRegex(
            body,
            r"if\s*\(\s*after_total\s*<\s*CLASSIC_INF_COST\s*\)",
        )

    def test_phase2_bomb_affected_mask_uses_the_same_player_origin(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_phase2_ready_action\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(selector)
        body = selector.group(0)
        saved_route_player = "const point candidate_start_player = player;"
        reset_origin = "&player, candidate_start_player"
        restore_route_player = "PlanningMutationMode::Simulation"
        affected_route = "SubtaskResult after ="
        sequence_estimate = "int after_total = estimate_phase2_sequence_cost"
        for token in (
            saved_route_player,
            reset_origin,
            restore_route_player,
            affected_route,
            sequence_estimate,
        ):
            self.assertIn(token, body)
        saved_index = body.index(saved_route_player)
        reset_index = body.index(reset_origin, saved_index)
        affected_index = body.index(affected_route, reset_index)
        estimate_index = body.index(sequence_estimate, affected_index)
        self.assertLess(saved_index, reset_index)
        self.assertLess(reset_index, affected_index)
        self.assertLess(affected_index, estimate_index)

    def test_classic_joint_order_extends_across_straight_task_boundaries(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        self.assertIn("classic_extend_straight_execution_plan", code_without_comments)
        self.assertRegex(
            code_without_comments,
            r"classic_extend_straight_execution_plan\s*\([\s\S]*?"
            r"classic_select_joint_route\s*\(",
        )
        self.assertIn("SimpleVector<Action> execution_path", code_without_comments)
        self.assertRegex(
            code_without_comments,
            r"execute_plan_step_by_step\s*\(\s*execution_path\s*,[^;]*"
            r"&task_boundary_points\s*\)",
        )

    def test_executor_groups_straight_runs_across_move_and_push_types(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        executor = re.search(
            r"bool\s+SemanticSolver::execute_plan_step_by_step\s*\(.*?"
            r"^\}",
            source,
            re.S | re.M,
        )

        self.assertIsNotNone(executor)
        body = executor.group(0)
        self.assertIn("straight_run_end", body)
        self.assertIn("straight_run_start", body)
        self.assertIn("straight_run_motion_target", body)
        self.assertIn("suppress_intermediate_capture", body)
        self.assertIn("control_stop_points", body)
        self.assertIn("task_span_can_continue_control_run", body)

    def test_any_angle_move_planner_replaces_the_diagonal_patch_chain(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        executor = extract_cpp_function(
            source, "bool SemanticSolver::execute_plan_step_by_step"
        )

        self.assertIn("safe_any_angle_rebuild_move_runs", source)
        self.assertIn("safe_any_angle_rebuild_move_runs", header)
        self.assertNotIn("furthest_clear_on_chord", source)
        self.assertNotIn("find_obstacle_approach_cell", source)
        self.assertNotIn("diagonal_segment_reposition_runs", source)
        self.assertNotIn("#if !DIAGONAL_MOVE_ENABLED", executor)
        reshape_call = executor.index("if (!reshape_move_runs_to_low_turns())")
        any_angle_call = executor.index("if (!safe_any_angle_rebuild_move_runs(")
        self.assertLess(reshape_call, any_angle_call)
        self.assertRegex(
            executor,
            r"#if\s+DIAGONAL_MOVE_ENABLED[\s\S]*?"
            r"safe_any_angle_rebuild_move_runs[\s\S]*?#endif",
        )

    def test_any_angle_visibility_uses_dynamic_expanded_aabb_occupancy(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        planner = extract_cpp_function(
            source, "bool SemanticSolver::safe_any_angle_rebuild_move_runs"
        )

        self.assertIn("segment_intersects_open_expanded_cell", planner)
        self.assertIn("swept_move_segment_clear", planner)
        self.assertIn("sim_box_active", planner)
        self.assertIn("sim_bombs", planner)
        self.assertIn("sim_walls", planner)
        self.assertIn("apply_simulated_blast", planner)
        self.assertIn("nearest_bomb", planner)
        self.assertIn("sim_target_available", planner)
        self.assertIn("sim_target_available[completion_target] = false", planner)
        self.assertNotIn("bool pushed_again", planner)
        self.assertIn("rows > SOLVER_REPLAY_MAX_ROWS", planner)
        self.assertIn("cols > SOLVER_REPLAY_MAX_COLS", planner)
        self.assertNotIn("segment_touches_expanded_corner_interior", planner)
        self.assertNotIn("diagonal_segment_clear", planner)

    def test_any_angle_route_score_is_distance_then_segment_count(self):
        planner = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        policy = Path("Project/CODE/any_angle_route_policy.h").read_text(
            encoding="utf-8", errors="replace"
        )

        comparator = re.search(
            r"inline\s+bool\s+any_angle_route_score_better\s*\(.*?^\}",
            policy,
            re.S | re.M,
        )
        self.assertIsNotNone(comparator)
        body = comparator.group(0)
        turns = body.index("lhs.turns")
        physical_segments = body.index("lhs.physical_segments")
        length = body.index("any_angle_stable_length_key(lhs.length_cm)")
        waypoints = body.index("lhs.waypoint_count")
        self.assertLess(length, physical_segments)
        self.assertLess(physical_segments, turns)
        self.assertLess(turns, waypoints)
        self.assertIn("any_angle_choose_bounded_corner_route", planner)
        self.assertNotIn("lhs.segments", policy)
        self.assertIn("any_angle_stable_length_key", planner)

    def test_any_angle_planner_only_rewrites_bounded_adjacent_axis_turns(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        planner = extract_cpp_function(
            source, "bool SemanticSolver::safe_any_angle_rebuild_move_runs"
        )

        self.assertIn("any_angle_choose_bounded_corner_route", planner)
        self.assertIn("original_segments", planner)
        self.assertIn("first_axis", planner)
        self.assertIn("second_axis", planner)
        self.assertIn("const bool orthogonal = first_axis != second_axis", planner)
        self.assertIn("candidate.segment_count <= 2", planner)
        self.assertIn("any_angle_candidate_respects_boundary_segment_limit", planner)
        self.assertIn("s == 0 && has_incoming", planner)
        self.assertNotIn("advance_any_angle_frontier", planner)
        self.assertNotIn("node_count * node_count", planner)

    def test_any_angle_local_rewrite_preserves_observation_boundaries(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        planner = extract_cpp_function(
            source, "bool SemanticSolver::safe_any_angle_rebuild_move_runs"
        )

        self.assertIn("pending_observation", planner)
        self.assertIn("segment_crosses_pending_observation", planner)
        self.assertIn("split_original_axis_at_observations", planner)
        self.assertIn("pending_observation(step_point)", planner)
        self.assertIn("append_original_run", planner)
        self.assertIn("protected_run", planner)

    def test_any_angle_executor_groups_only_exact_collinear_diagonal_legs(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        policy = Path("Project/CODE/task_spanning_execution.h").read_text(
            encoding="utf-8", errors="replace"
        )
        executor = extract_cpp_function(
            source, "bool SemanticSolver::execute_plan_step_by_step"
        )

        self.assertIn("exact_segment_direction", executor)
        self.assertIn("point run_dir = exact_segment_direction", executor)
        self.assertIn("task_span_can_continue_control_run", executor)
        self.assertIn("task_span_axis_direction", policy)
        self.assertIn("const int divisor = a > 0 ? a : 1", policy)
        self.assertNotIn("if (run_dr != 0 && run_dc != 0) break;", executor)

    def test_only_axis_terminal_move_and_push_share_one_physical_command(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        executor = extract_cpp_function(
            source, "bool SemanticSolver::execute_plan_step_by_step"
        )

        self.assertIn("final_move_push_merge[i] = 1u", executor)
        self.assertIn("const bool move_is_axis", executor)
        self.assertRegex(
            executor,
            r"move_is_axis\s*=\s*\(move_dr\s*==\s*0\)\s*!=\s*"
            r"\(move_dc\s*==\s*0\)",
        )
        self.assertRegex(
            executor,
            r"(?s)move_is_axis.*?move_dir\s*==\s*push_dir.*?"
            r"final_move_push_merge\[i\]\s*=\s*1u",
        )
        self.assertIn(
            "state_target_pos = merged_with_push ? effective_action.player_to : action.pos",
            executor,
        )

    def test_path_optimizer_preserves_straight_push_compression(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        optimizer = extract_cpp_function(
            source,
            "SimpleVector<Action> optimizePathNodes(\n"
            "    const SimpleVector<Action>& rawPath",
        )

        self.assertIn(
            "if (act.type != ActionType::MOVE && act.type != ActionType::PUSH)",
            optimizer,
        )
        self.assertIn("if (next_act.type != act.type) break", optimizer)
        self.assertIn("if (act.type == ActionType::PUSH)", optimizer)

    def test_turn_priority_accepts_detour_then_prefers_distance_and_segments(self):
        def score_better(lhs, rhs):
            lhs_turns, lhs_length, lhs_segments, lhs_waypoints = lhs
            rhs_turns, rhs_length, rhs_segments, rhs_waypoints = rhs
            if lhs_turns != rhs_turns:
                return lhs_turns < rhs_turns
            lhs_length_key = round(lhs_length * 1000.0)
            rhs_length_key = round(rhs_length * 1000.0)
            if lhs_length_key != rhs_length_key:
                return lhs_length_key < rhs_length_key
            if lhs_segments != rhs_segments:
                return lhs_segments < rhs_segments
            return lhs_waypoints < rhs_waypoints

        # A route with one fewer direction change may be slightly longer.
        self.assertTrue(score_better((1, 29.0, 2, 2), (2, 28.284, 3, 3)))

        # With equal turns, physical distance is secondary even when the
        # shorter route contains a required same-direction stop.
        self.assertTrue(score_better((1, 60.0, 3, 2), (1, 83.246, 2, 2)))

        # A direct diagonal and the same line split at an integer waypoint are
        # equal-distance routes. Tiny accumulation noise must not let the split
        # route beat the direct `(6,13) -> (5,14)` family.
        direct = (0, 56.568542, 1, 1)
        split = (0, 28.284272 + 28.284270, 1, 2)
        self.assertTrue(score_better(direct, split))

    def test_reported_axial_push_stance_beats_longer_diagonal_approach(self):
        start = (11, 14)
        target = (8, 14)
        box = (8, 13)
        wall = (9, 13)
        push_to = (8, 13)

        self.assertEqual((target[0], target[1] - 1), box)
        self.assertEqual((target[0] + 1, target[1] - 1), wall)
        # The vertical centerline is exactly on the open expanded-cell
        # boundary of both obstacles, so the C++ sweep treats it as clear.
        self.assertTrue(all(obstacle[1] + 1 == start[1] for obstacle in (box, wall)))

        axial_approach = (9, 14)
        diagonal_approach = (8, 15)
        axial_directions = [(-1, 0), (-1, 0), (0, -1)]
        diagonal_directions = [(-3, 1), (0, -1), (0, -1)]
        axial_turns = sum(
            previous != current
            for previous, current in zip(axial_directions, axial_directions[1:])
        )
        diagonal_turns = sum(
            previous != current
            for previous, current in zip(diagonal_directions, diagonal_directions[1:])
        )
        axial_move_cm = (
            math.dist(start, axial_approach) + math.dist(axial_approach, target)
        ) * 20.0
        diagonal_move_cm = (
            math.dist(start, diagonal_approach)
            + math.dist(diagonal_approach, target)
        ) * 20.0

        self.assertEqual(axial_turns, 1)
        self.assertEqual(diagonal_turns, 1)
        self.assertAlmostEqual(axial_move_cm, 60.0)
        self.assertAlmostEqual(diagonal_move_cm, 20.0 * (math.sqrt(10.0) + 1.0))
        self.assertLess(axial_move_cm, diagonal_move_cm)
        axial_score = (axial_turns, axial_move_cm, 2, 2)
        diagonal_score = (diagonal_turns, diagonal_move_cm, 2, 2)
        self.assertLess(axial_score, diagonal_score)
        self.assertEqual(
            (push_to[0] - target[0], push_to[1] - target[1]),
            axial_directions[-1],
        )

    def test_wall_box_target_layout_prefers_four_executable_runs(self):
        def segment_clear(start, end, obstacles):
            def intersects_open_expanded_cell(obstacle):
                t_enter, t_exit = 0.0, 1.0
                for origin, delta, center in (
                    (start[0], end[0] - start[0], obstacle[0]),
                    (start[1], end[1] - start[1], obstacle[1]),
                ):
                    lower, upper = center - 1.0, center + 1.0
                    if delta == 0.0:
                        if not lower < origin < upper:
                            return False
                        continue
                    a = (lower - origin) / delta
                    b = (upper - origin) / delta
                    if a > b:
                        a, b = b, a
                    t_enter = max(t_enter, a)
                    t_exit = min(t_exit, b)
                    if not t_enter < t_exit:
                        return False
                return max(t_enter, 0.0) < min(t_exit, 1.0)

            def touches_expanded_corner_interior(obstacle):
                dr = end[0] - start[0]
                dc = end[1] - start[1]
                if dr == 0 or dc == 0:
                    return False
                t_enter, t_exit = 0.0, 1.0
                for origin, delta, center in (
                    (start[0], dr, obstacle[0]),
                    (start[1], dc, obstacle[1]),
                ):
                    a = (center - 1.0 - origin) / delta
                    b = (center + 1.0 - origin) / delta
                    if a > b:
                        a, b = b, a
                    t_enter = max(t_enter, a)
                    t_exit = min(t_exit, b)
                    if t_enter > t_exit:
                        return False
                lo = max(t_enter, 0.0)
                hi = min(t_exit, 1.0)
                return (0.0 < lo < 1.0) or (0.0 < hi < 1.0)

            return all(
                not intersects_open_expanded_cell(obstacle)
                and not touches_expanded_corner_interior(obstacle)
                for obstacle in obstacles
            )

        wall = (5, 13)
        box = (6, 14)
        targets = {(5, 12), (4, 14)}
        obstacles = {wall, box}
        self.assertTrue(targets.isdisjoint(obstacles))

        expected = [(6, 13), (6, 12), (4, 12), (4, 14), (5, 14)]
        push_player_to = (6, 14)
        self.assertTrue(
            all(
                segment_clear(start, end, obstacles)
                for start, end in zip(expected, expected[1:])
            )
        )
        self.assertEqual(
            [
                (
                    0 if end[0] == start[0] else (1 if end[0] > start[0] else -1),
                    0 if end[1] == start[1] else (1 if end[1] > start[1] else -1),
                )
                for start, end in zip(expected, expected[1:])
            ],
            [(0, -1), (-1, 0), (0, 1), (1, 0)],
        )

        # The old diagonal chain hides a wall-corner touch by making the
        # tangent point an edge endpoint. It therefore needs a real stop and
        # is five physical segments including the final axial PUSH run.
        diagonal_split = [(6, 10), (5, 11), (4, 12), (2, 14)]
        self.assertTrue(
            all(
                segment_clear(start, end, obstacles)
                for start, end in zip(diagonal_split, diagonal_split[1:])
            )
        )
        self.assertFalse(segment_clear((6, 10), (2, 14), obstacles))
        # The final MOVE into the push stance and the PUSH have the same down
        # direction. They are one physical command: (4,14)->(5,14)->(6,14).
        logical_directions = [
            (
                0 if end[0] == start[0] else (1 if end[0] > start[0] else -1),
                0 if end[1] == start[1] else (1 if end[1] > start[1] else -1),
            )
            for start, end in zip(expected, expected[1:])
        ]
        final_push_direction = (
            push_player_to[0] - expected[-1][0],
            push_player_to[1] - expected[-1][1],
        )
        self.assertEqual(logical_directions[-1], final_push_direction)
        physical_directions = logical_directions + [final_push_direction]
        expected_physical_segments = 1 + sum(
            previous != current
            for previous, current in zip(physical_directions, physical_directions[1:])
        )
        self.assertEqual(expected_physical_segments, 4)
        split_diagonal_physical_segments = 5
        self.assertLess(expected_physical_segments, split_diagonal_physical_segments)

    def test_any_angle_overlapping_turn_rewrites_use_run_level_dp(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        planner = extract_cpp_function(
            source, "bool SemanticSolver::safe_any_angle_rebuild_move_runs"
        )

        self.assertIn("best_lengths", planner)
        self.assertIn("best_segment_counts", planner)
        self.assertIn("take_pair", planner)
        self.assertIn("s += 2", planner)
        self.assertIn("original_stops[s] != 0u", planner)
        self.assertNotIn("advance_any_angle_frontier", planner)

    def test_any_angle_terminal_remains_the_original_bounded_endpoint(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        planner = extract_cpp_function(
            source, "bool SemanticSolver::safe_any_angle_rebuild_move_runs"
        )

        self.assertIn("grid_terminal", planner)
        self.assertIn("blocked_cell(from) || blocked_cell(to)", planner)
        self.assertIn("candidate.waypoints[w]", planner)
        self.assertIn("original_segments[s + 1]", planner)
        self.assertIn("append_original_run", planner)
        self.assertIn("SAFE_ANY_ANGLE_STOP_AFTER", planner)
        self.assertNotIn("build_axial_terminal_candidates", planner)

    def test_any_angle_required_stop_survives_executor_compaction(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        executor = extract_cpp_function(
            source, "bool SemanticSolver::execute_plan_step_by_step"
        )

        self.assertRegex(
            executor,
            r"plan\[last_unit_end\]\.box_char\s*==\s*"
            r"SAFE_ANY_ANGLE_STOP_AFTER",
        )
        self.assertIn("motion_set_segment_profile(dx, dy", executor)
        self.assertNotIn("profile_dir = normalize_axis_step(player, target_pos)", executor)

    def test_bomb_routes_rank_dependency_then_vehicle_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        selector = re.search(
            r"bool\s+SemanticSolver::select_bomb_route\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        objective = re.search(
            r"enum\s+class\s+BombRouteObjective[^\{]*\{([^}]*)\}", header, re.S
        )

        self.assertIsNotNone(selector)
        self.assertIsNotNone(objective)
        self.assertIn("DISTANCE_FIRST", objective.group(1))
        self.assertIn("DEPENDENCY_FIRST", objective.group(1))
        self.assertNotIn("SCORE_FIRST", objective.group(1))
        self.assertNotIn("COST_FIRST", objective.group(1))
        self.assertIn("dependency_gain > selected->dependency_gain", selector.group(0))
        self.assertRegex(
            selector.group(0), r"route_distance_better\s*\(\s*route_distance"
        )
        self.assertNotIn("SEMANTIC_PREID_MAX_BOMB_COST", selector.group(0))
        self.assertNotIn("BombRouteObjective::SCORE_FIRST", code_without_comments)
        self.assertNotIn("BombRouteObjective::COST_FIRST", code_without_comments)

    def test_bomb_subtask_waits_for_distance_optimal_goal(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        subtask = re.search(
            r"SemanticSolver::SubtaskResult\s+SemanticSolver::solve_subtask_by_pos"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(subtask)
        self.assertNotIn("if (exploded)", subtask.group(0))
        self.assertIn("best_goal_idx", subtask.group(0))

    def test_preid_bomb_candidates_rank_dependency_then_vehicle_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        preid = re.search(
            r"bool\s+SemanticSolver::semantic_preid_pick_bomb_candidate\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(preid)
        body = preid.group(0)
        self.assertRegex(
            header,
            r"struct\s+PreIdBombCandidate\s*\{[^}]*int\s+bomb_distance",
        )
        self.assertIn("int best_bomb_distance = bomb_route.route_distance;", body)
        self.assertRegex(
            body,
            r"(?s)dependency_gain\s*>\s*target_best->dependency_gain.*?"
            r"route_distance_better\s*\(\s*best_bomb_distance\s*,\s*-score",
        )
        self.assertIn(
            "target_best->bomb_distance = best_bomb_distance;", body
        )

    def test_subtask_search_uses_vehicle_distance_for_boxes_and_bombs(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        self.assertIn(
            "static bool s_compare_box_route_costs = false;", source
        )
        self.assertIn(
            "static bool s_use_vehicle_box_route_cost = true;", source
        )
        self.assertIn(
            "bool use_vehicle_route_cost = s_use_vehicle_box_route_cost;",
            source,
        )
        self.assertNotIn(
            "!is_bomb_task && s_use_vehicle_box_route_cost", source
        )

    def test_monotone_candidate_branch_bound_is_admissible_and_vehicle_only(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        chooser = re.search(
            r"auto\s+choose_monotone_three_segment_candidate\s*=\s*"
            r"\[&\]\(int\s+incumbent_score,\s*int\s+incumbent_turns,"
            r"\s*const\s+BoxRouteCost\*\s+incumbent_route_cost\)"
            r"\s*->\s*SubtaskResult\s*\{.*?"
            r"(?=\n\s*auto\s+try_alternating_tail_rewrite)",
            source,
            re.S,
        )

        self.assertIsNotNone(chooser)
        body = chooser.group(0)
        self.assertIn("int best_score = incumbent_score;", body)
        self.assertIn("int best_turns = incumbent_turns;", body)
        self.assertIn("int lower_bound =", body)
        self.assertRegex(
            body,
            r"lower_bound\s*>\s*reference_effective_distance\s*\)\s*return;",
        )
        self.assertNotRegex(body, r"lower_bound\s*>=\s*reference_effective_distance")
        self.assertLess(
            body.index("lower_bound > reference_effective_distance"),
            body.index("build_segment_push_candidate"),
        )
        self.assertRegex(
            source,
            r"choose_monotone_three_segment_candidate\s*\(\s*"
            r"result_score\s*,\s*result_turns\s*,\s*"
            r"use_vehicle_route_cost\s*\?\s*&result_route_cost\s*:\s*RT_NULL\s*\)",
        )

    def test_fixed_push_segment_skips_zero_length_walk_bfs(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        builder = re.search(
            r"auto\s+build_segment_push_candidate\s*=\s*\[&\].*?"
            r"(?=\n\s*auto\s+choose_monotone_three_segment_candidate)",
            source,
            re.S,
        )

        self.assertIsNotNone(builder)
        body = builder.group(0)
        self.assertIn("if (!(sim_player == push_pos))", body)
        guard = body.index("if (!(sim_player == push_pos))")
        bfs = body.index("bfs_path(sim_player, push_pos")
        push = body.index("Action push;")
        self.assertLess(guard, bfs)
        self.assertLess(bfs, push)
        guarded_walk, _ = extract_braced_block_after(
            body, "if (!(sim_player == push_pos))"
        )
        self.assertIn("bfs_path(sim_player, push_pos", guarded_walk)

    def test_dynamic_dependency_and_enroute_observation_are_generic(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        interleaved = re.search(
            r"SemanticProgressOutcome\s+"
            r"SemanticSolver::semantic_try_interleaved_progress\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        preid_loop = re.search(
            r"bool\s+SemanticSolver::semantic_preid_run_loop\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        enroute = re.search(
            r"bool\s+SemanticSolver::semantic_try_enroute_observation_prefix\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(interleaved)
        self.assertIsNotNone(preid_loop)
        self.assertIsNotNone(enroute)
        self.assertNotIn("bomb_count > 1", interleaved.group(0))
        self.assertNotIn("box_slot_count", interleaved.group(0))
        self.assertNotIn("target_slot_count", interleaved.group(0))
        self.assertIn("known_task_physically_blocked && bomb_count > 0", interleaved.group(0))
        self.assertRegex(
            preid_loop.group(0),
            r"s_preid_dependency_priority\s*&&\s*candidate\.dependency_gain\s*<=\s*0",
        )
        self.assertNotIn("allow_target_interrupt", enroute.group(0))
        self.assertNotIn('strcmp(reason, "bomb-enroute")', enroute.group(0))

    def test_residual_bomb_candidates_minimize_total_vehicle_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        residual = re.search(
            r"SemanticSolver::ResidualGainResult\s*\n"
            r"SemanticSolver::semantic_try_residual_bomb_gain\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(residual)
        body = residual.group(0)
        self.assertRegex(
            body,
            r"semantic_vehicle_total\s*\(\s*route_distance\s*,\s*"
            r"after_total",
        )
        self.assertRegex(
            body,
            r"semantic_vehicle_net_gain\s*\(\s*base_total\s*,\s*"
            r"route_distance\s*,\s*after_total",
        )
        self.assertRegex(
            body,
            r"route_distance_better\s*\(\s*total_vehicle_distance",
        )
        self.assertNotIn("saving - route_cost", body)
        self.assertNotIn("SEMANTIC_RESIDUAL_BOMB_EVAL_LIMIT", body)
        self.assertNotIn("CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT", body)

    def test_classic_bomb_evaluation_uses_vehicle_distance_units(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        delta_assignment = re.search(
            r"bool\s+SemanticSolver::classic_assignment_has_finite_solution_with_delta"
            r"\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        self.assertIsNotNone(delta_assignment)
        self.assertIn(
            "score_vehicle_grid_distance(res.path)",
            delta_assignment.group(0),
        )
        self.assertIn("classic_assignment_vehicle_cost(",
                      delta_assignment.group(0))
        self.assertNotIn("score_subtask_result(res)", delta_assignment.group(0))

        for name in (
            "classic_try_path_bomb_unblock",
            "classic_try_bomb_gain_unblock",
            "classic_estimate_bomb_unblock_cost",
            "classic_try_bomb_unblock_assignment",
        ):
            function = re.search(
                rf"(?:bool|int)\s+SemanticSolver::{name}\s*\(.*?^\}}",
                code_without_comments,
                re.S | re.M,
            )
            self.assertIsNotNone(function, name)
            self.assertIn("select_distance_first_bomb_route", function.group(0), name)

        self.assertGreaterEqual(
            code_without_comments.count("select_distance_first_bomb_route("),
            7,
        )

        for obsolete_limit in (
            "CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT",
            "CLASSIC_BOMB_GAIN_EVAL_LIMIT",
            "CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT",
            "CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT",
            "CLASSIC_POST_PUSH_BOMB_PAIR_LIMIT",
            "CLASSIC_POST_PUSH_BOMB_EVAL_LIMIT",
        ):
            self.assertNotIn(obsolete_limit, code_without_comments)

        greedy = re.search(
            r"bool\s+SemanticSolver::classic_solve_greedy\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        self.assertIsNotNone(greedy)
        post_push = re.search(
            r"auto\s+try_post_push_route_bomb_gain\s*=.*?"
            r"(?=\n\s*auto\s+try_improving_progress_prefix)",
            greedy.group(0),
            re.S | re.M,
        )
        self.assertIsNotNone(post_push)
        self.assertIn("classic_assignment_has_finite_solution", post_push.group(0))
        self.assertIn(
            "int total_vehicle_distance = route.route_distance + after_total;",
            post_push.group(0),
        )
        self.assertRegex(
            post_push.group(0),
            r"route_distance_better\s*\(\s*total_vehicle_distance",
        )
        self.assertNotIn("gain > best_gain", post_push.group(0))

    def test_preid_mixed_cost_never_gates_dynamic_dependency(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        self.assertNotIn("SEMANTIC_PREID_MAX_BOMB_COST", code_without_comments)
        self.assertNotIn(
            "SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST", code_without_comments
        )
        for obsolete_macro in (
            "SEMANTIC_PREID_MAX_BOMB_COST",
            "SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST",
            "CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT",
            "CLASSIC_BOMB_GAIN_EVAL_LIMIT",
            "CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT",
            "CLASSIC_POST_PUSH_BOMB_PAIR_LIMIT",
            "CLASSIC_POST_PUSH_BOMB_EVAL_LIMIT",
            "CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT",
            "SEMANTIC_RESIDUAL_BOMB_EVAL_LIMIT",
            "CLASSIC_BOMB_PUSH_COST_NUM",
            "CLASSIC_BOMB_PUSH_COST_DEN",
        ):
            self.assertNotIn(obsolete_macro, header)

    def test_searches_are_not_truncated_by_fixed_attempt_or_candidate_counts(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        for obsolete_limit in (
            "SEMANTIC_OBSERVE_BOMB_CAND_LIMIT",
            "SEMANTIC_PREID_MAX_ITER",
            "SEMANTIC_PREID_MAX_BOMBS_USED",
            "SEMANTIC_PREID_NEAR_BOMB_WALL_LIMIT",
            "SEMANTIC_PREID_GRAPH_PERFECT_VERIFY_LIMIT",
        ):
            self.assertNotIn(obsolete_limit, header)
            self.assertNotIn(obsolete_limit, code_without_comments)

        self.assertNotRegex(code_without_comments, r"iterations\s*>\s*\d+")
        self.assertNotIn("iteration limit reached", source)

    def test_large_subtask_cache_does_not_consume_the_rtt_thread_heap_budget(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        self.assertRegex(
            source,
            r"AT_SDRAM_SECTION\s*\(\s*static\s+SubtaskCacheEntry\s+"
            r"s_subtask_cache\s*\[\s*SUBTASK_CACHE_CAPACITY\s*\]\s*\)\s*;",
        )

    def test_subtask_cache_uses_bucket_index_without_reducing_capacity(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertRegex(
            source,
            r"s_subtask_cache\s*\[\s*SUBTASK_CACHE_CAPACITY\s*\]",
        )
        self.assertIn("s_subtask_cache_bucket_heads", source)
        self.assertIn("unlink_subtask_cache_entry", source)
        self.assertIn("link_subtask_cache_entry", source)
        self.assertRegex(
            source,
            r"s_subtask_cache_bucket_heads\s*\[\s*"
            r"env_hash\s*%\s*SUBTASK_CACHE_BUCKET_COUNT\s*\]",
        )

    def test_phase2_sequence_memo_uses_bucket_index_and_exact_match(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertRegex(
            source,
            r"s_phase2_sequence_memo\s*\[\s*PHASE2_SEQUENCE_MEMO_CAPACITY\s*\]",
        )
        self.assertIn("s_phase2_sequence_bucket_heads", source)
        self.assertIn("unlink_sequence_memo_entry", source)
        self.assertIn("link_sequence_memo_entry", source)
        self.assertIn("sequence_memo_matches(e)", source)
        self.assertRegex(
            source,
            r"s_phase2_sequence_bucket_heads\s*\[\s*"
            r"seq_hash\s*%\s*PHASE2_SEQUENCE_BUCKET_COUNT\s*\]",
        )

    def test_solver_result_caches_use_uniform_sdram_capacity_without_pruning(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertRegex(
            source,
            r"#define\s+SUBTASK_CACHE_CAPACITY\s+16384",
        )
        self.assertRegex(
            source,
            r"AT_SDRAM_SECTION\s*\(\s*static\s+SubtaskCacheEntry\s+"
            r"s_subtask_cache\s*\[\s*SUBTASK_CACHE_CAPACITY\s*\]\s*\)",
        )
        self.assertRegex(
            source,
            r"#define\s+PHASE2_SEQUENCE_MEMO_CAPACITY\s+8192",
        )
        self.assertRegex(
            source,
            r"AT_SDRAM_SECTION\s*\(\s*static\s+Phase2SequenceMemoEntry\s+"
            r"s_phase2_sequence_memo\s*\[\s*PHASE2_SEQUENCE_MEMO_CAPACITY\s*\]\s*\)",
        )

    def test_simple_vector_assignment_reuses_an_existing_capacity(self):
        header = Path("Project/CODE/simple_vector.h").read_text(
            encoding="utf-8", errors="replace"
        )
        assignment = re.search(
            r"SimpleVector&\s+operator=\s*\(const\s+SimpleVector&\s+other\)"
            r"(?P<body>.*?)SimpleVector&\s+operator=\s*\(SimpleVector&&",
            header,
            re.S,
        )

        self.assertIsNotNone(assignment)
        body = assignment.group("body")
        self.assertIn("capacity < other.capacity", body)
        self.assertIn("data == NULL", body)
        self.assertIn("if (data)", body)

    def test_segment_route_rewrite_reuses_scratch_vectors(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        for name in (
            "segment_actions_scratch",
            "segment_obstacles_scratch",
        ):
            self.assertIn(name, source)
            self.assertIn(f"{name}.clear()", source)

    def test_bfs_path_cache_uses_large_sdram_bucket_index_and_exact_match(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertRegex(source, r"#define\s+BFS_PATH_CACHE_CAPACITY\s+16384")
        self.assertRegex(source, r"#define\s+BFS_PATH_CACHE_BUCKET_COUNT\s+8192")
        self.assertRegex(
            source,
            r"AT_SDRAM_SECTION\s*\(\s*static\s+BfsPathCacheEntry\s+"
            r"s_bfs_path_cache\s*\[\s*BFS_PATH_CACHE_CAPACITY\s*\]\s*\)",
        )
        self.assertIn("s_bfs_path_cache_bucket_heads", source)
        self.assertIn("unlink_bfs_path_cache_entry", source)
        self.assertIn("link_bfs_path_cache_entry", source)
        self.assertIn("bfs_path_cache_matches(e)", source)

    def test_bounded_root_reuses_current_round_cost_and_assignment(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        selector = re.search(
            r"bool\s+SemanticSolver::classic_select_bounded_route\s*\(.*?^\}",
            source,
            re.S | re.M,
        )
        self.assertIsNotNone(selector)
        selector_body = selector.group(0)
        for current_round_input in ("root_cost", "root_n", "root_assignment"):
            self.assertIn(current_round_input, selector_body)
        self.assertRegex(
            selector_body,
            r"classic_evaluate_bounded_sequence\s*\([^;]*root_cost"
            r"[^;]*root_assignment",
        )

        main_call = re.search(
            r"classic_select_bounded_route\s*\(\s*box_indices\s*,\s*nb\s*,"
            r"\s*tgt_indices\s*,\s*nt\s*,(?P<inputs>.*?)&joint_choice\s*\)",
            source,
            re.S,
        )
        self.assertIsNotNone(main_call)
        for current_round_input in ("cost", "n", "assignment"):
            self.assertIn(current_round_input, main_call.group("inputs"))

    def test_subtask_bfs_cache_hits_use_borrowed_path_view(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertIn("struct BfsPathView", header)
        self.assertIn("BfsPathView* borrowed_path", header)
        cache_hit = re.search(
            r"if\s*\(bfs_path_cache_matches\(e\)\)\s*\{(?P<body>.*?)\n\s*\}",
            source,
            re.S,
        )
        self.assertIsNotNone(cache_hit)
        self.assertIn("borrowed_path", cache_hit.group("body"))
        self.assertIn("e.path", cache_hit.group("body"))

        borrowed_calls = re.findall(
            r"BfsPathView\s+borrowed_walk\s*;.*?"
            r"bfs_path\s*\([^;]*&borrowed_walk\s*\)",
            source,
            re.S,
        )
        self.assertGreaterEqual(len(borrowed_calls), 3)

    def test_temporary_solver_performance_probes_are_removed(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        for marker in (
            "SolverPerfPathProbe",
            "SolverPerfPathScope",
            "s_perf_path_probe",
            "s_solver_alloc_calls",
            "s_solver_free_calls",
            "s_solver_alloc_bytes",
            "[DEBUG-perf",
        ):
            self.assertNotIn(marker, source)

    def test_goal_distance_cache_keys_current_wall_environment(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        policy = Path("Project/CODE/planning_cache_state.h").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertIn("SolverGoalDistanceCache s_goal_distance_cache", source)
        self.assertIn("s_goal_distance_cache.lookup", source)
        self.assertIn("s_goal_distance_cache.store", source)
        self.assertIn("target_pos.x", source)
        self.assertIn("target_pos.y", source)
        self.assertIn("wall_grid", source)
        self.assertIn("class GoalDistanceCache", policy)
        self.assertIn("walls", policy)
        self.assertNotIn("s_cached_goal_wall_grid", source)

    def test_environment_cache_hits_require_exact_layout_epoch(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )

        self.assertIn("solver_cache_sync_layout", source)
        self.assertIn("s_solver_cache_layouts", source)
        self.assertIn("SOLVER_CACHE_LAYOUT_CAPACITY", source)
        self.assertIn("const uint8_t wall = grid[r][c] == '#' ? 1u : 0u", source)
        self.assertIn("entry.grid[r][c] != wall", source)
        self.assertIn("entry.hash == layout_hash && walls_match(entry)", source)
        self.assertIn("entry.grid[r][c] = grid[r][c] == '#' ? 1u : 0u", source)
        self.assertNotIn("s_solver_cache_layout_epoch", source)
        self.assertIn("uint32_t layout_epoch;", source)
        self.assertIn("e.layout_epoch == layout_epoch", source)
        self.assertIn("e.layout_epoch != layout_epoch", source)
        self.assertIn("decision_cache_layout_epoch", source)
        self.assertRegex(
            source,
            r"decision_cache_hash\s*==\s*hash\s*&&\s*"
            r"decision_cache_layout_epoch\s*==\s*layout_epoch",
        )

    def test_new_phase3_handoff_logs_use_global_log_gate(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        self.assertIn("continue level transition by policy", source)
        self.assertIn("dock visual target reached", source)
        self.assertIn("#if ENABLE_RETURN_RECHECK_COMPENSATION", source)

    def test_user_accepted_duct_motion_corrections_are_preserved(self):
        defaults = Path("Project/CODE/motion_parameter_defaults.h").read_text(
            encoding="utf-8", errors="replace"
        )
        # Preserve the user's current tuning without baking a historical value
        # into the source audit.  Each direction must have all three segment
        # entries and the segments must remain internally consistent.
        values = {}
        for seg in ("SEG0", "SEG1", "SEG2"):
            for direction in ("LEFT", "RIGHT"):
                match = re.search(
                    rf"#define\s+DUCT_BODY_{direction}_CORRECTION_{seg}"
                    rf"\s+\(([-+0-9.eE]+)\)",
                    defaults,
                )
                self.assertIsNotNone(match)
                values[(direction, seg)] = match.group(1)
        for direction in ("LEFT", "RIGHT"):
            self.assertEqual(values[(direction, "SEG0")], values[(direction, "SEG1")])
            self.assertEqual(values[(direction, "SEG0")], values[(direction, "SEG2")])

    def test_level_task_verify_remaps_in_place_without_incrementing_count(self):
        switches = Path("Project/CODE/project_compile_switches.h").read_text(
            encoding="utf-8", errors="replace"
        )
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        solver_header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        uart = Path("Project/CODE/serial_uart.c").read_text(
            encoding="utf-8", errors="replace"
        )
        camera = Path("openartplus_map/main.py").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        uart_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", uart, flags=re.S
        )

        self.assertRegex(
            switches,
            r"#define\s+LEVEL_TASK_VERIFY_ENABLED\s+\(\s*[01]\s*\)",
        )
        self.assertIn("ENABLE_LEVEL_TASK_VERIFY", camera)
        self.assertIn("start_zone_rearm_wait_map_in_place_for_level_verify", uart)
        self.assertIn("start_zone_build_level_verify_empty_map", uart)
        self.assertIn("semantic_level_task_verify_is_pending", uart)
        self.assertIn(
            "start_zone_rearm_wait_map_in_place_for_level_verify",
            code_without_comments,
        )
        self.assertIn("level_verify_empty_complete", code_without_comments)
        self.assertIn("semantic_level_task_verify_clear", uart_without_comments)
        self.assertIn("solver_level_verify_pick_uncover_step", source)
        self.assertIn("level_verify_try_uncover_and_remap", code_without_comments)
        self.assertIn("LEVEL_VERIFY_UNCOVER_MAX_RETRIES", code_without_comments)
        self.assertIn("map_validation.valid()", code_without_comments)
        self.assertIn("TOO_MANY_BOXES_FOR_TARGETS", code_without_comments)
        self.assertIn("level_verify_uncover", code_without_comments)
        self.assertIn("LEVEL_VERIFY_UNSOLVABLE_DOCK_DWELL_MS", solver_header)
        self.assertIn("execute_phase3_return_and_advance", code_without_comments)
        self.assertIn("level_verify_unsolvable", code_without_comments)
        self.assertIn("should_return_after_verify_unsolvable", code_without_comments)
        dwell = re.search(
            r"#define\s+LEVEL_VERIFY_UNSOLVABLE_DOCK_DWELL_MS\s+(\d+)u",
            solver_header,
        )
        self.assertIsNotNone(dwell)
        self.assertGreater(int(dwell.group(1)), 3000)
        unsolvable = re.search(
            r"should_return_after_verify_unsolvable\s*=\s*\[\&\]\s*\(const char\* stage\)"
            r".*?execute_phase3_return_and_advance\s*\(\s*LEVEL_VERIFY_UNSOLVABLE_DOCK_DWELL_MS\s*\)",
            code_without_comments,
            re.S,
        )
        self.assertIsNotNone(unsolvable)
        self.assertIn("level_verify_resume", unsolvable.group(0))
        self.assertNotIn("g_auto_run_count++", unsolvable.group(0))
        phase3_call = re.search(
            r"if\s*\(\s*!execute_phase3_return_and_advance\s*\(\s*0u\s*\)\s*\)\s*\{"
            r"\s*stage_abort\s*\(\s*\"phase3\"\s*\)\s*;",
            code_without_comments,
            re.S,
        )
        self.assertIsNotNone(phase3_call)
        count_in_phase3 = re.search(
            r"bool\s+SemanticSolver::execute_phase3_return_and_advance"
            r".*?g_auto_run_count\+\+",
            source,
            re.S,
        )
        self.assertIsNotNone(count_in_phase3)
        wait_abs = re.search(
            r"fresh ABS accepted before solver.*?"
            r"motion_heading_prepare_for_solver\s*\(\s*\)\s*;",
            uart_without_comments,
            re.S,
        )
        self.assertIsNotNone(wait_abs)
        self.assertNotIn("current_angle_start_flag = 0", wait_abs.group(0))
        self.assertNotIn("SysAnglePID_flag = 0", wait_abs.group(0))
        self.assertNotIn("rt_thread_mdelay(10)", wait_abs.group(0))

        verify_block = re.search(
            r"stage_done\s*\(\s*\"phase2\"\s*\)\s*;"
            r".*?LEVEL_TASK_VERIFY_ENABLED"
            r".*?start_zone_rearm_wait_map_in_place_for_level_verify\s*\(\s*\)\s*;"
            r".*?return\s*;",
            code_without_comments,
            re.S,
        )
        self.assertIsNotNone(verify_block)
        self.assertNotIn("g_auto_run_count++", verify_block.group(0))
        self.assertNotIn("trigger_leave_start_zone", verify_block.group(0))

        count_increment = code_without_comments.find("g_auto_run_count++")
        phase3_enter = code_without_comments.find(
            "Phase 3: Returning to Start"
        )
        self.assertGreater(count_increment, 0)
        self.assertGreater(phase3_enter, 0)
        self.assertGreater(count_increment, phase3_enter)

        reject = re.search(
            r"int\s+semantic_empty_map_should_reject\s*\(\s*void\s*\)\s*\{(?P<body>.*?)\n\}",
            code_without_comments,
            re.S,
        )
        self.assertIsNotNone(reject)
        self.assertIn("g_level_task_verify_pending", reject.group("body"))
        self.assertIn("GAME_LEVEL_COUNT", reject.group("body"))

    def test_one_shot_return_does_not_gate_level_transition_on_dock_result(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        handoff = re.search(
            r"if\s*\(\s*!return_reached\s*\)\s*\{"
            r"(?P<body>.*?)\}\s*else\s*\{"
            r"(?P<reached>.*?)\}",
            code_without_comments,
            re.S,
        )

        self.assertIsNotNone(handoff)
        body = handoff.group("body")
        self.assertIn("#if ENABLE_RETURN_RECHECK_COMPENSATION", body)
        self.assertIn("continue level transition by policy", body)
        self.assertNotIn('stage_abort("phase3")', body)
        self.assertNotIn("return;", body)

    def test_interleaved_progress_compares_against_observation_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        interleaved = re.search(
            r"SemanticProgressOutcome\s+"
            r"SemanticSolver::semantic_try_interleaved_progress\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(interleaved)
        body = interleaved.group(0)
        self.assertNotIn("SEMANTIC_PREFIX_MAX_ACTIONS", body)
        self.assertIn("next_observation_distance", body)
        self.assertRegex(
            body,
            r"semantic_preid_run_loop\s*\([^;]*optional_bomb_distance_limit",
        )
        self.assertRegex(
            body,
            r"semantic_select_uncertain_box_prefix\s*\(\s*"
            r"next_observation_distance\s*,\s*&uncertain_prefix\s*\)",
        )
        self.assertRegex(
            body,
            r"semantic_execute_uncertain_box_prefix\s*\(\s*reason\s*,"
            r"\s*uncertain_prefix\s*\)",
        )
        self.assertRegex(
            body,
            r"execute_bomb_task\s*\([^;]*optional_bomb_distance_limit",
        )
        self.assertRegex(
            header,
            r"semantic_select_uncertain_box_prefix\s*\("
            r"\s*int\s+max_vehicle_distance",
        )
        self.assertRegex(
            header,
            r"semantic_execute_uncertain_box_prefix\s*\("
            r"\s*const\s+char\*\s+reason",
        )

    def test_phase2_sequence_memo_keys_physical_mapping_indices(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        estimator = re.search(
            r"int\s+SemanticSolver::estimate_phase2_sequence_cost\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(estimator)
        body = estimator.group(0)
        for field in ("mapping_box_index", "mapping_target_index"):
            self.assertIn(f"int {field}[MAX_BOXES]", body)
            self.assertIn(f"e.{field}[m]", body)
            self.assertIn(f"e.{field}[i] =", body)
        self.assertIn("mix_u32((uint32_t)mapping[m].box_index)", body)
        self.assertIn("mix_u32((uint32_t)mapping[m].target_index)", body)

    def test_classic_assignment_and_greedy_rank_vehicle_distance_first(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        real_cost = re.search(
            r"int\s+SemanticSolver::classic_compute_real_cost\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        raw_cost = re.search(
            r"SolverCostResult\s+SemanticSolver::classic_compute_raw_cost\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        greedy = re.search(
            r"bool\s+SemanticSolver::classic_solve_greedy\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(real_cost)
        self.assertIsNotNone(raw_cost)
        self.assertIsNotNone(greedy)
        self.assertNotIn("classic_try_fast_cost", real_cost.group(0))
        self.assertIn("return classic_compute_raw_cost(box_idx, target_idx).cost", real_cost.group(0))
        self.assertIn("score_vehicle_grid_distance(res.path)", raw_cost.group(0))
        self.assertIn("classic_assignment_vehicle_cost(", raw_cost.group(0))
        self.assertIn("distance_now", greedy.group(0))
        self.assertIn("mixed_score", greedy.group(0))
        self.assertIn("classic_completion_rank_better(", greedy.group(0))
        self.assertRegex(
            greedy.group(0),
            r"\{total\s*,\s*vehicle_turns_now\s*,\s*"
            r"box_route_penalty_now\s*,\s*mixed_now",
        )

    def test_classic_joint_search_optimizes_assignment_and_order_by_car_distance(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        evaluator = re.search(
            r"SemanticSolver::ClassicJointCost\s+"
            r"SemanticSolver::classic_evaluate_joint_sequence\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        selector = re.search(
            r"bool\s+SemanticSolver::classic_select_joint_route\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        greedy = re.search(
            r"bool\s+SemanticSolver::classic_solve_greedy\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(evaluator)
        self.assertIsNotNone(selector)
        self.assertIsNotNone(greedy)

        body = evaluator.group(0)
        self.assertIsNotNone(
            re.search(
                r"for\s*\([^)]*bi[^)]*box_count[^)]*\).*?"
                r"for\s*\([^)]*ti[^)]*target_count[^)]*\)",
                body,
                re.S,
            )
        )
        self.assertIn("score_vehicle_grid_distance(res.path)", body)
        self.assertIn("apply_box_target_entry_policy(&res, target_pos)", body)
        self.assertIn("set_player_position_components(", body)
        self.assertIn("set_box_active(boxes, box_count, bi, false)", body)
        self.assertIn("&classic_target_occupied[consumed_target]", body)
        self.assertIn("PlanningMutationMode::Simulation", body)
        self.assertIn("classic_evaluate_joint_sequence(memo)", body)
        self.assertRegex(
            body,
            r"int\s+total_distance\s*=\s*classic_route_saturating_add\s*\(\s*"
            r"immediate_distance\s*,\s*tail\.distance",
        )
        self.assertIn("ClassicSequenceRank candidate_rank", body)
        self.assertIn("classic_sequence_rank_better(candidate_rank, best_rank)", body)
        for forbidden in (
            "depth_limit",
            "evaluation_limit",
            "candidate_limit",
            "CLASSIC_USE_FULL_LOOKAHEAD",
        ):
            self.assertNotIn(forbidden, body)

        selector_body = selector.group(0)
        self.assertIn("classic_evaluate_joint_sequence(memo)", selector_body)
        self.assertIn("choice.distance", selector_body)
        self.assertIn("choice.first_distance", selector_body)

        greedy_body = greedy.group(0)
        self.assertIn("classic_select_joint_route(", greedy_body)
        self.assertIn("joint_choice.total_distance", greedy_body)
        self.assertIn("!joint_plan_found", greedy_body)
        self.assertRegex(header, r"struct\s+ClassicJointCost\s*\{")
        self.assertRegex(header, r"struct\s+ClassicJointMemoEntry\s*\{")
        self.assertRegex(header, r"struct\s+ClassicJointSearchResult\s*\{")

    def test_preid_chain_search_has_no_fixed_cost_gate_or_bounded_queue(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )
        preid = re.search(
            r"bool\s+SemanticSolver::semantic_preid_pick_bomb_candidate\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )
        chain = re.search(
            r"void\s+SemanticSolver::eval_chain_for_box\s*\(.*?^\}",
            code_without_comments,
            re.S | re.M,
        )

        self.assertIsNotNone(preid)
        self.assertIsNotNone(chain)
        self.assertNotRegex(preid.group(0), r"best\.bomb_cost\s*>\s*\d+")
        self.assertIn("SimpleVector<point> neighbors", chain.group(0))
        self.assertNotRegex(chain.group(0), r"point\s+neighbors\s*\[\s*\d+\s*\]")

    def test_solver_completion_flow_fails_closed_on_physical_state(self):
        source = Path("Project/CODE/semantic_solver_port.cpp").read_text(
            encoding="utf-8", errors="replace"
        )
        header = Path("Project/CODE/semantic_solver_port.h").read_text(
            encoding="utf-8", errors="replace"
        )
        code_without_comments = re.sub(
            r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S
        )

        self.assertRegex(header, r"\bbool\s+classic_solve_phase2\s*\(\s*\)\s*;")
        self.assertIsNotNone(
            re.search(
                r"if\s*\(\s*!classic_solve_phase2\s*\(\s*\)\s*\)\s*\{"
                r".*?stage_abort\s*\(\s*\"phase2_classic\"\s*\)\s*;"
                r".*?return(?:\s+SolveResult::FAILED)?\s*;.*?\}",
                code_without_comments,
                re.S,
            )
        )

        phase3_start = code_without_comments.index("bool return_reached = false;")
        phase3_end = code_without_comments.index(
            "trigger_leave_start_zone();", phase3_start
        )
        phase3 = code_without_comments[phase3_start:phase3_end]
        self.assertNotRegex(
            phase3,
            r"return_reached\s*=\s*\([^;]*MOVE_RESULT_VISUAL_DEGRADED_PASS",
        )
        self.assertRegex(
            phase3,
            r"return_reached\s*=\s*\(\s*move_ret\s*==\s*MOVE_RESULT_REACHED\s*\)\s*;",
        )
        self.assertIsNotNone(
            re.search(
                r"if\s*\(\s*!return_reached\s*\)\s*\{"
                r".*?stage_abort\s*\(\s*\"phase3\"\s*\)\s*;"
                r".*?return(?:\s+SolveResult::FAILED)?\s*;.*?\}",
                phase3,
                re.S,
            )
        )

        executor_start = code_without_comments.index(
            "bool SemanticSolver::execute_plan_step_by_step"
        )
        executor_end = code_without_comments.index(
            "\nbool SemanticSolver::", executor_start + 1
        )
        executor = code_without_comments[executor_start:executor_end]
        self.assertNotRegex(
            executor,
            r"boxes\[[^\]]+\]\.id\s*==\s*(?:a|effective_action)\.box_char",
        )

        constructor_start = code_without_comments.index(
            "SemanticSolver::SemanticSolver(const char* map_str)"
        )
        constructor_end = code_without_comments.index(
            "\nSemanticSolver::~SemanticSolver", constructor_start
        )
        constructor = code_without_comments[constructor_start:constructor_end]
        self.assertIn("uint32_t total_start_tick;", header)
        self.assertLess(
            constructor.index("total_start_tick = rt_tick_get();"),
            constructor.index("parse_map(map_str);"),
        )
        self.assertIn("uint32_t t_solve_start = total_start_tick;", code_without_comments)

    def test_defaults_to_com8(self):
        args = sdbg_capture.build_parser().parse_args(["--output", "capture"])
        self.assertEqual(args.port, "COM8")

    def test_sdbg_preflight_accepts_any_nonempty_map_registry(self):
        self.assertTrue(hasattr(sdbg_capture, "SDBG_LIST_RE"))
        self.assertRegex(
            "[SDBG] Available maps:\n  [0] arbitrary_input  (Semantic)",
            sdbg_capture.SDBG_LIST_RE,
        )

    def test_detects_active_box_at_car_destination(self):
        lines = [
            "[SDBG_AI] step=3/5 action=MOVE obj=- move=R1 "
            "car=(2,2)->(2,3) obj_move=none delivered=0 delta=none "
            "boxes=A@(2,3):on:v1:rA,B@(4,4):done:v1:rB "
            "bombs=none targets=none status=\"\""
        ]
        self.assertEqual(sdbg_capture.count_car_box_overlaps(lines), 1)

    def test_ignores_done_box_at_car_destination(self):
        lines = [
            "[SDBG_AI] step=3/5 action=PUSH_BOX obj=A move=R1 "
            "car=(2,2)->(2,3) obj_move=A:(2,3)->(2,4) delivered=1 "
            "delta=box:A:(2,3)->(2,4):on->done "
            "boxes=A@(2,3):done:v1:rA bombs=none targets=none status=\"\""
        ]
        self.assertEqual(sdbg_capture.count_car_box_overlaps(lines), 0)

    def test_detects_abnormal_solver_markers(self):
        markers = sdbg_capture.find_abnormal_markers(
            "Solve ended\n#FATAL# allocator assertion failed\n"
        )
        self.assertEqual(markers, ["#FATAL#", "assertion"])

    def test_canonical_ai_ignores_interleaved_background_log(self):
        clean = (
            "[SDBG_AI] schema=v1 coords=g0(row,col) map=1:map_1 solved=1 "
            "solving=0 frames=1 moves=0 idx=0 truncated=0\n"
            "[SDBG_AI] step=0/0 action=INIT obj=- move=S0 "
            "car=(6,1)->(6,1) obj_move=none delivered=0 delta=none "
            "boxes=A@(9,3):on:v1:rA bombs=*@(8,2) "
            "targets=0@(10,14):v1:r0 status=\"\"\n"
        )
        noisy = clean.replace(
            "delta=none",
            "delta[ALARM_DISPLAY] ready page=1 labels=1-14\nnone",
        )
        expected = (
            "[SDBG_AI] schema=v1 map=1:map_1 solved=1 "
            "frames=1 moves=0 truncated=0\n"
            "[SDBG_AI] step=0/0 action=INIT obj=- move=S0 "
            "car=(6,1)->(6,1) boxes=A@(9,3):on:v1:rA "
            "bombs=*@(8,2) targets=0@(10,14):v1:r0"
        )
        self.assertEqual(sdbg_capture.canonicalize_ai_replay(clean), expected)
        self.assertEqual(sdbg_capture.canonicalize_ai_replay(noisy), expected)

    def test_canonical_ai_preserves_coordinate_boundaries(self):
        row_1_col_11 = sdbg_capture.canonicalize_ai_replay(
            make_ai_replay("A@(1,11):on:v1:rA")
        )
        row_11_col_1 = sdbg_capture.canonicalize_ai_replay(
            make_ai_replay("A@(11,1):on:v1:rA")
        )

        self.assertIn("boxes=A@(1,11):on:v1:rA", row_1_col_11)
        self.assertIn("boxes=A@(11,1):on:v1:rA", row_11_col_1)
        self.assertNotEqual(row_1_col_11, row_11_col_1)
        self.assertNotEqual(
            hashlib.sha256(row_1_col_11.encode("utf-8")).hexdigest(),
            hashlib.sha256(row_11_col_1.encode("utf-8")).hexdigest(),
        )

    def test_canonical_ai_pipeline_preserves_box_invariants(self):
        canonical = sdbg_capture.canonicalize_ai_replay(
            make_ai_replay("A@(2,3):on:v1:rA")
        )
        lines = canonical.splitlines()

        self.assertEqual(sdbg_capture.count_car_box_overlaps(lines), 1)
        self.assertEqual(
            sdbg_capture.count_active_boxes_in_final_frame(lines), 1
        )
        self.assertIsNone(sdbg_capture.count_active_boxes_in_final_frame([]))

    def test_replay_allows_only_one_pushed_object_change_per_frame(self):
        trace = make_ai_trace(
            [
                {
                    "action": "INIT",
                    "boxes": "Q@(4,4):on:v1:rQ,R@(6,6):on:v1:rR",
                    "bombs": "*@(5,5)",
                },
                {
                    "action": "PUSH_BOX",
                    "boxes": "Q@(4,5):on:v1:rQ,R@(6,6):on:v1:rR",
                    "bombs": "*@(5,6)",
                    "delta": (
                        "box:Q:(4,4)->(4,5):on->on;"
                        "bomb:(5,5)->(5,6)"
                    ),
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["frames_checked"], 1)
        self.assertEqual(report["multi_object_change_frames"], 1)
        self.assertTrue(
            any("changed 2 pushed objects" in item for item in report["violations"])
        )

    def test_replay_rejects_synthetic_or_remote_semantic_verification(self):
        trace = make_ai_trace(
            [
                {
                    "car_from": (7, 8),
                    "car_to": (7, 8),
                    "boxes": "C@(6,8):on:v0:r?,D@(2,12):on:v0:r?",
                    "targets": "1@(8,8):v0:r?",
                },
                {
                    "car_from": (7, 8),
                    "car_to": (7, 8),
                    "boxes": "C@(6,8):on:v1:rC,D@(2,12):on:v1:rD",
                    "targets": "1@(8,8):v0:r?",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["semantic_verification_transitions"], 2)
        self.assertEqual(report["multi_semantic_verification_frames"], 1)
        self.assertEqual(report["invalid_semantic_verifications"], 1)
        self.assertTrue(any("verified 2 semantic objects" in item
                            for item in report["violations"]))
        self.assertTrue(any("box D@(2,12) verified from car (7, 8)" in item
                            for item in report["violations"]))

    def test_replay_accepts_one_adjacent_semantic_verification(self):
        trace = make_ai_trace(
            [
                {
                    "car_from": (7, 8),
                    "car_to": (7, 8),
                    "boxes": "C@(6,8):on:v0:r?",
                    "targets": "1@(8,8):v0:r?",
                },
                {
                    "car_from": (7, 8),
                    "car_to": (7, 8),
                    "boxes": "C@(6,8):on:v1:rC",
                    "targets": "1@(8,8):v0:r?",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["semantic_verification_transitions"], 1)
        self.assertEqual(report["multi_semantic_verification_frames"], 0)
        self.assertEqual(report["invalid_semantic_verifications"], 0)
        self.assertEqual(report["violations"], [])

    def test_replay_rejects_more_than_two_n_minus_one_camera_observations(self):
        trace = make_ai_trace(
            [
                {
                    "car_from": (2, 2),
                    "car_to": (2, 2),
                    "boxes": "A@(2,3):on:v0:r-,B@(4,3):on:v0:r-",
                    "targets": "0@(2,5):v0:r-,1@(4,5):v0:r-",
                },
                {
                    "car_from": (2, 2),
                    "car_to": (2, 2),
                    "boxes": "A@(2,3):on:v1:rA,B@(4,3):on:v0:r-",
                    "targets": "0@(2,5):v0:r-,1@(4,5):v0:r-",
                },
                {
                    "car_from": (2, 2),
                    "car_to": (4, 2),
                    "boxes": "A@(2,3):on:v1:rA,B@(4,3):on:v1:rB",
                    "targets": "0@(2,5):v0:r-,1@(4,5):v0:r-",
                },
                {
                    "car_from": (4, 2),
                    "car_to": (2, 4),
                    "boxes": "A@(2,3):on:v1:rA,B@(4,3):on:v1:rB",
                    "targets": "0@(2,5):v1:r0,1@(4,5):v0:r-",
                },
                {
                    "car_from": (2, 4),
                    "car_to": (4, 4),
                    "boxes": "A@(2,3):on:v1:rA,B@(4,3):on:v1:rB",
                    "targets": "0@(2,5):v1:r0,1@(4,5):v1:r1",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report.get("semantic_pair_count"), 2)
        self.assertEqual(report.get("semantic_observation_upper_bound"), 3)
        self.assertEqual(report["semantic_verification_transitions"], 4)
        self.assertTrue(any("exceeds 2n-1 bound 3" in item
                            for item in report["violations"]))

    def test_replay_accepts_verification_before_the_car_moves_away(self):
        trace = make_ai_trace(
            [
                {
                    "car_from": (10, 11),
                    "car_to": (10, 13),
                    "targets": "0@(10,14):v0:r?",
                },
                {
                    "car_from": (10, 13),
                    "car_to": (10, 7),
                    "targets": "0@(10,14):v1:r0",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["semantic_verification_transitions"], 1)
        self.assertEqual(report["invalid_semantic_verifications"], 0)
        self.assertEqual(report["violations"], [])

    def test_classic_route_quality_reconstructs_box_detours_and_missed_opportunity(self):
        targets = ".@(4,4):v0:r-,.@(2,5):v0:r-"
        trace = make_ai_trace([
            {
                "action": "INIT", "car_from": (4, 2), "car_to": (4, 2),
                "boxes": "$@(4,3):on:v0:r-,$@(2,3):on:v0:r-",
                "targets": targets,
            },
            {
                "action": "MOVE", "move": "U1",
                "car_from": (4, 2), "car_to": (3, 2),
                "boxes": "$@(4,3):on:v0:r-,$@(2,3):on:v0:r-",
                "targets": targets,
            },
            {
                "action": "PUSH_BOX", "obj": "$", "move": "R1",
                "car_from": (2, 2), "car_to": (2, 3),
                "obj_move": "$:(2,3)->(2,4)",
                "delta": "box:$:(2,3)->(2,4):on->on",
                "boxes": "$@(4,3):on:v0:r-,$@(2,4):on:v0:r-",
                "targets": targets,
            },
            {
                "action": "PUSH_BOX", "obj": "$", "move": "L1",
                "car_from": (2, 5), "car_to": (2, 4),
                "obj_move": "$:(2,4)->(2,3)",
                "delta": "box:$:(2,4)->(2,3):on->on",
                "boxes": "$@(4,3):on:v0:r-,$@(2,3):on:v0:r-",
                "targets": targets,
            },
            {
                "action": "PUSH_BOX", "obj": "$", "move": "R2",
                "car_from": (2, 2), "car_to": (2, 4),
                "obj_move": "$:(2,3)->(2,5)",
                "delta": "box:$:(2,3)->(2,5):on->done",
                "boxes": "$@(4,3):on:v0:r-,$@(2,5):done:v0:r-",
                "targets": targets,
            },
            {
                "action": "MOVE", "move": "D2",
                "car_from": (2, 4), "car_to": (4, 2),
                "boxes": "$@(4,3):on:v0:r-,$@(2,5):done:v0:r-",
                "targets": targets,
            },
            {
                "action": "PUSH_BOX", "obj": "$", "move": "R1",
                "car_from": (4, 2), "car_to": (4, 3),
                "obj_move": "$:(4,3)->(4,4)",
                "delta": "box:$:(4,3)->(4,4):on->done",
                "boxes": "$@(4,4):done:v0:r-,$@(2,5):done:v0:r-",
                "targets": targets,
            },
        ])
        report = sdbg_capture.analyze_classic_route_quality(trace)

        self.assertEqual(report["box_count"], 2)
        self.assertEqual(report["direct_reversals"], 2)
        self.assertEqual(report["revisited_cells"], 2)
        self.assertEqual(report["nonmonotone_push_cells"], 1)
        self.assertEqual(report["interrupted_push_runs"], 0)
        self.assertEqual(report["intermediate_target_crossings"], 0)
        self.assertEqual(report["zero_approach_target_opportunities"], 3)
        self.assertEqual(report["deferred_zero_approach_target_opportunities"], 2)
        self.assertEqual(report["tracking_errors"], [])

    def test_replay_records_split_same_direction_push_commands(self):
        trace = make_ai_trace(
            [
                {
                    "action": "PUSH_BOX",
                    "obj": "A",
                    "move": "R1",
                    "obj_move": "A:(5,2)->(5,3)",
                    "car_from": (5, 1),
                    "car_to": (5, 2),
                    "boxes": "A@(5,3):on:v1:rA",
                },
                {
                    "action": "WAIT",
                    "car_from": (5, 2),
                    "car_to": (5, 2),
                    "boxes": "A@(5,3):on:v1:rA",
                },
                {
                    "action": "PUSH_BOX",
                    "obj": "A",
                    "move": "R1",
                    "obj_move": "A:(5,3)->(5,4)",
                    "car_from": (5, 2),
                    "car_to": (5, 3),
                    "boxes": "A@(5,4):on:v1:rA",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["split_same_direction_push_runs"], 1)
        self.assertEqual(report["violations"], [])

    def test_replay_records_split_straight_run_across_distinct_classic_boxes(self):
        trace = make_ai_trace(
            [
                {
                    "action": "PUSH_BOX",
                    "obj": "$",
                    "move": "D2",
                    "obj_move": "$:(2,6)->(4,6)",
                    "car_from": (1, 6),
                    "car_to": (3, 6),
                    "boxes": "$@(4,6):done:v0:r-,$@(7,6):on:v0:r-",
                },
                {
                    "action": "PUSH_BOX",
                    "obj": "$",
                    "move": "D4",
                    "obj_move": "$:(7,6)->(8,6)",
                    "car_from": (3, 6),
                    "car_to": (7, 6),
                    "boxes": "$@(4,6):done:v0:r-,$@(8,6):done:v0:r-",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["split_same_direction_push_runs"], 1)
        self.assertEqual(report["violations"], [])

    def test_replay_explosion_ends_straight_push_run(self):
        trace = make_ai_trace(
            [
                {
                    "action": "PUSH_BOMB",
                    "obj": "*",
                    "move": "U1",
                    "obj_move": "*:(9,8)->(8,8)",
                    "car_from": (10, 8),
                    "car_to": (9, 8),
                    "bombs": "*@(8,8)",
                },
                {
                    "action": "EXPLODE",
                    "obj": "*",
                    "move": "S0",
                    "car_from": (9, 8),
                    "car_to": (9, 8),
                    "bombs": "none",
                },
                {
                    "action": "WAIT",
                    "car_from": (9, 8),
                    "car_to": (9, 8),
                    "bombs": "none",
                },
                {
                    "action": "PUSH_BOX",
                    "obj": "C",
                    "move": "U2",
                    "obj_move": "C:(7,8)->(6,8)",
                    "car_from": (9, 8),
                    "car_to": (7, 8),
                    "boxes": "C@(6,8):done:v0:r-",
                    "bombs": "none",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["split_same_direction_push_runs"], 0)
        self.assertFalse(any("split same-direction push" in item
                             for item in report["violations"]))

    def test_replay_accepts_one_straight_command_moving_multiple_boxes(self):
        trace = make_ai_trace(
            [
                {
                    "action": "INIT",
                    "car_from": (1, 6),
                    "car_to": (1, 6),
                    "boxes": "Q@(2,6):on:v1:rQ,R@(7,6):on:v1:rR",
                },
                {
                    "action": "PUSH_BOX",
                    "obj": "Q",
                    "move": "D6",
                    "obj_move": "Q:(2,6)->(4,6)",
                    "car_from": (1, 6),
                    "car_to": (7, 6),
                    "boxes": "Q@(4,6):done:v1:rQ,R@(8,6):done:v1:rR",
                    "delta": (
                        "box:Q:(2,6)->(4,6):on->done;"
                        "box:R:(7,6)->(8,6):on->done"
                    ),
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["multi_object_change_frames"], 0)
        self.assertEqual(report["max_pushed_objects_changed"], 2)
        self.assertEqual(report["violations"], [])

    def test_replay_accepts_one_merged_push_command(self):
        trace = make_ai_trace(
            [
                {
                    "action": "PUSH_BOX",
                    "obj": "A",
                    "move": "R2",
                    "car_from": (5, 1),
                    "car_to": (5, 3),
                    "boxes": "A@(5,4):on:v1:rA",
                },
                {
                    "action": "WAIT",
                    "car_from": (5, 3),
                    "car_to": (5, 3),
                    "boxes": "A@(5,4):on:v1:rA",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["split_same_direction_push_runs"], 0)
        self.assertEqual(report["violations"], [])

    def test_replay_rejects_discontinuous_vehicle_trace(self):
        trace = make_ai_trace(
            [
                {"action": "INIT", "car_from": (3, 3), "car_to": (3, 3)},
                {"action": "MOVE", "car_from": (8, 8), "car_to": (8, 9)},
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace, (12, 16))

        self.assertEqual(report["discontinuous_vehicle_frames"], 1)
        self.assertTrue(any("vehicle trace discontinuity" in item
                            for item in report["violations"]))

    def test_explode_consumes_one_bomb_without_changing_active_boxes(self):
        dimensions = (9, 13)
        trace = make_ai_trace(
            [
                {
                    "action": "INIT",
                    "boxes": "Q@(4,4):on:v1:rQ,R@(6,6):done:v1:rR",
                    "bombs": "*@(4,6),*@(7,7)",
                },
                {
                    "action": "EXPLODE",
                    "obj": "*",
                    "obj_move": "*:removed",
                    "boxes": "Q@(4,4):on:v1:rQ,R@(6,6):done:v1:rR",
                    "bombs": "*@(7,7)",
                    "delta": "bomb_count:2->1;grid:(4,6)#>-",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace, dimensions)

        self.assertEqual(report["invalid_explode_frames"], 0)
        self.assertEqual(report["invalid_wall_delta_frames"], 0)
        self.assertEqual(report["violations"], [])

    def test_explode_rejects_wrong_bomb_count_and_active_box_change(self):
        trace = make_ai_trace(
            [
                {
                    "action": "INIT",
                    "boxes": "Q@(4,4):on:v1:rQ",
                    "bombs": "*@(4,6),*@(7,7)",
                },
                {
                    "action": "EXPLODE",
                    "obj": "*",
                    "obj_move": "*:removed",
                    "boxes": "Q@(4,5):on:v1:rQ",
                    "bombs": "none",
                    "delta": (
                        "box:Q:(4,4)->(4,5):on->on;"
                        "bomb_count:2->0;grid:(4,6)#>-"
                    ),
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["invalid_explode_frames"], 1)
        self.assertTrue(
            any("expected exactly one consumed" in item for item in report["violations"])
        )
        self.assertTrue(
            any("changed active box" in item for item in report["violations"])
        )

    def test_wall_deltas_are_removals_and_avoid_known_outer_border(self):
        rows, cols = 9, 13
        trace = make_ai_trace(
            [
                {
                    "action": "INIT",
                    "bombs": "*@(4,6),*@(7,7)",
                },
                {
                    "action": "EXPLODE",
                    "obj": "*",
                    "obj_move": "*:removed",
                    "bombs": "*@(7,7)",
                    "delta": (
                        f"bomb_count:2->1;grid:(0,{cols // 2})#>-,"
                        f"({rows // 2},{cols // 2})->#"
                    ),
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace, (rows, cols))

        self.assertEqual(report["invalid_wall_delta_frames"], 1)
        self.assertTrue(any("outer border" in item for item in report["violations"]))
        self.assertTrue(any("is not a removal" in item for item in report["violations"]))

    def test_wall_removals_require_dimensions_for_outer_border_validation(self):
        trace = make_ai_trace(
            [
                {"action": "INIT", "bombs": "*@(3,3)"},
                {
                    "action": "EXPLODE",
                    "obj": "*",
                    "obj_move": "*:removed",
                    "bombs": "none",
                    "delta": "bomb_count:1->0;grid:(0,0)#>-,(80,120)#>-",
                },
            ]
        )

        report = sdbg_capture.analyze_replay_invariants(trace)

        self.assertEqual(report["invalid_wall_delta_frames"], 1)
        self.assertTrue(any("map dimensions unavailable" in item
                            for item in report["violations"]))

    def test_parses_map_dimensions_when_sdbg_info_provides_them(self):
        self.assertEqual(
            sdbg_capture.parse_map_dimensions("  Size    : 17 x 23\n"),
            (17, 23),
        )
        self.assertIsNone(sdbg_capture.parse_map_dimensions("Size unavailable"))


class VerificationTests(unittest.TestCase):
    def test_exposes_generic_route_regression_validator(self):
        self.assertTrue(hasattr(verify_fast_solve, "validate_route_regression"))

    def test_acceptance_requires_reference_without_fixed_case_or_repeat_set(self):
        self.assertTrue(hasattr(verify_fast_solve, "validate_acceptance"))
        records = passing_records()
        references = [dict(record) for record in records]

        self.assertEqual(
            verify_fast_solve.validate_acceptance(records, references), []
        )
        self.assertTrue(
            any(
                "reference summary" in error
                for error in verify_fast_solve.validate_acceptance(records, [])
            )
        )

    def test_route_regression_honors_uniform_runtime_override(self):
        candidate = [make_record(101, 9000, 10, 9, "A" * 64, 50)]
        reference = [make_record(101, 9000, 10, 9, "B" * 64, 50)]

        self.assertEqual(
            verify_fast_solve.validate_route_regression(
                candidate, reference, max_elapsed_ms=10000
            ),
            [],
        )

    def test_rejects_endpoint_only_route_distance_records(self):
        records = passing_records()
        records[0]["vehicle_grid_distance_source"] = "endpoint_fallback"

        errors = verify_fast_solve.validate_records(records)

        self.assertTrue(
            any("vehicle_grid_distance_source" in error for error in errors)
        )

    def test_loaders_accept_only_delimited_v3_route_artifacts(self):
        metadata = reference_metadata()
        records = []
        for index in range(3):
            record = make_record(index, 120, 42, 41, "A" * 64, 55)
            record["map_digest"] = metadata["map_digests"][str(index)]
            record["mode"] = metadata["mode"]
            record["blast_radius"] = metadata["blast_radius"]
            records.append(record)
        self.assertEqual(sdbg_capture.AI_CANONICAL_FORMAT, "delimited-v3")
        self.assertEqual(verify_fast_solve.CANONICAL_FORMAT, "delimited-v3")
        with tempfile.TemporaryDirectory() as directory:
            summary = write_json(
                directory,
                "summary.json",
                {
                    "ai_canonical_format": "delimited-v3",
                    "reference_v3": metadata,
                    "maps": records,
                },
            )
            self.assertEqual(verify_fast_solve.load_records([summary]), records)

    def test_load_records_rejects_missing_or_mismatched_v3_identity(self):
        metadata = reference_metadata()
        record = make_record(0, 120, 42, 41, "A" * 64, 55)
        record.update(
            map_digest=metadata["map_digests"]["0"],
            mode=metadata["mode"],
            blast_radius=metadata["blast_radius"],
        )
        with tempfile.TemporaryDirectory() as directory:
            base = {
                "ai_canonical_format": "delimited-v3",
                "reference_v3": metadata,
                "maps": [record],
            }
            missing = dict(base)
            missing.pop("reference_v3")
            wrong_digest = json.loads(json.dumps(base))
            wrong_digest["maps"][0]["map_digest"] = "F" * 64
            for name, data in (("missing.json", missing), ("digest.json", wrong_digest)):
                with self.subTest(name=name):
                    with self.assertRaises(ValueError):
                        verify_fast_solve.load_records([write_json(directory, name, data)])

    def test_acceptance_rejects_v3_mode_radius_and_config_mismatch(self):
        records = passing_records()
        candidate = verify_fast_solve.RecordBatch(records, reference_metadata())
        reference = verify_fast_solve.RecordBatch(
            records,
            reference_metadata(mode="Bomb", blast_radius=0, config_sha256="D" * 64),
        )
        errors = verify_fast_solve.validate_acceptance(candidate, reference)
        self.assertTrue(any("reference_v3 mode" in error for error in errors))
        self.assertTrue(any("reference_v3 blast_radius" in error for error in errors))
        self.assertTrue(any("reference_v3 config_sha256" in error for error in errors))

    def test_load_records_rejects_wrong_format_and_shape(self):
        with tempfile.TemporaryDirectory() as directory:
            wrong_format = write_json(
                directory,
                "wrong-format.json",
                {"ai_canonical_format": "compact-v1", "maps": []},
            )
            wrong_root = write_json(directory, "wrong-root.json", [])
            wrong_maps = write_json(
                directory,
                "wrong-maps.json",
                {"ai_canonical_format": "delimited-v3", "maps": None},
            )

            for path in (wrong_format, wrong_root, wrong_maps):
                with self.subTest(path=path.name):
                    with self.assertRaises(ValueError):
                        verify_fast_solve.load_records([path])

    def test_accepts_any_map_set_that_meets_generic_invariants(self):
        self.assertEqual(verify_fast_solve.validate_records(passing_records()), [])

    def test_requires_replay_invariant_report_dimensions_and_schema_identity(self):
        for field in (
            "replay_invariant_violations",
            "map_dimensions",
            "ai_map_index",
        ):
            records = passing_records()
            records[0].pop(field)
            errors = verify_fast_solve.validate_records(records)
            self.assertTrue(any(field in error for error in errors), field)

        records = passing_records()
        records[0]["ai_map_index"] = 999
        errors = verify_fast_solve.validate_records(records)
        self.assertTrue(any("ai_map_index" in error for error in errors))

        records = passing_records()
        records[0]["replay_invariant_violations"] = None
        errors = verify_fast_solve.validate_records(records)
        self.assertTrue(any("replay_invariant_violations" in error for error in errors))

    def test_rejects_uniform_timing_budget_violation(self):
        records = passing_records()
        records[2]["elapsed_ms"] = 8000
        self.assertEqual(verify_fast_solve.validate_records(records), [])

        records[2]["elapsed_ms"] = 8001
        errors = verify_fast_solve.validate_records(records)
        self.assertTrue(any("elapsed_ms limit 8000" in error for error in errors))

    def test_rejects_overlap_and_abnormal_output(self):
        records = passing_records()
        records[2]["car_box_overlap_count"] = 1
        records[2]["abnormal_markers"] = ["stuck"]
        errors = verify_fast_solve.validate_records(records)
        self.assertTrue(any("overlap" in error for error in errors))
        self.assertTrue(any("abnormal" in error for error in errors))

    def test_capture_replay_invariant_marker_is_rejected(self):
        records = passing_records()
        report = {
            "violations": ["step 4: changed 2 pushed objects"],
        }
        records[0]["replay_invariant_violations"] = report["violations"]
        records[0]["abnormal_markers"].extend(
            sdbg_capture.replay_invariant_markers(report)
        )

        errors = verify_fast_solve.validate_records(records)

        self.assertTrue(any("replay_invariant" in error for error in errors))

    def test_replay_invariant_violations_are_rejected_without_marker_duplication(self):
        records = passing_records()
        records[0]["replay_invariant_violations"] = [
            "step 4: changed 2 pushed objects"
        ]

        errors = verify_fast_solve.validate_records(records)

        self.assertTrue(any("replay invariant violations" in error for error in errors))

    def test_repeated_inputs_must_be_stable_without_fixed_historical_path(self):
        records = passing_records()
        records[1]["ai_sha256"] = "F" * 64
        errors = verify_fast_solve.validate_records(records)
        self.assertTrue(any("repeated runs differ in ai_sha256" in error for error in errors))

    def test_route_regression_comparison_is_data_driven(self):
        reference = [
            make_record(101, 100, 10, 9, "A" * 64, 50),
            make_record(205, 100, 10, 9, "B" * 64, 80),
        ]
        candidate = [
            make_record(101, 100, 12, 11, "C" * 64, 49),
            make_record(205, 100, 8, 7, "D" * 64, 80),
        ]
        self.assertEqual(
            verify_fast_solve.validate_route_regression(candidate, reference), []
        )

        candidate[1]["vehicle_grid_distance"] = 81
        errors = verify_fast_solve.validate_route_regression(candidate, reference)
        self.assertTrue(any("regressed from 80 to 81" in error for error in errors))

    def test_route_regression_rejects_incomplete_candidate_before_comparison(self):
        reference = [make_record(101, 100, 10, 9, "A" * 64, 50)]
        candidate = [make_record(101, 100, 8, 7, "B" * 64, 40)]
        candidate[0]["active_boxes_final"] = 1

        errors = verify_fast_solve.validate_route_regression(candidate, reference)

        self.assertTrue(any("active boxes remain" in error for error in errors))
        self.assertFalse(any("vehicle_grid_distance regressed" in error for error in errors))

    def test_route_regression_requires_candidate_coverage(self):
        reference = [
            make_record(101, 100, 10, 9, "A" * 64, 50),
            make_record(205, 100, 10, 9, "B" * 64, 80),
        ]
        candidate = [make_record(101, 100, 8, 7, "C" * 64, 49)]

        errors = verify_fast_solve.validate_route_regression(candidate, reference)

        self.assertTrue(any("missing reference inputs: map_205" in error for error in errors))

    def test_route_regression_uses_shortest_valid_duplicate_reference(self):
        reference = [
            make_record(101, 100, 10, 9, "A" * 64, 40),
            make_record(101, 100, 12, 11, "B" * 64, 60),
        ]
        candidate = [make_record(101, 100, 8, 7, "C" * 64, 50)]

        errors = verify_fast_solve.validate_route_regression(candidate, reference)

        self.assertTrue(any("regressed from 40 to 50" in error for error in errors))

    def test_route_regression_ignores_invalid_reference_runs(self):
        invalid = make_record(101, 100, 10, 9, "A" * 64, 30)
        invalid["active_boxes_final"] = 1
        reference = [make_record(101, 100, 12, 11, "B" * 64, 50), invalid]
        candidate = [make_record(101, 100, 8, 7, "C" * 64, 49)]

        self.assertEqual(
            verify_fast_solve.validate_route_regression(candidate, reference), []
        )


if __name__ == "__main__":
    unittest.main()

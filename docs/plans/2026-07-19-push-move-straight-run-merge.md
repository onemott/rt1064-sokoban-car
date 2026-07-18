# PUSH To MOVE Straight-Run Merge Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Merge a same-direction `PUSH -> MOVE` pair into one physical straight segment while preserving ordered PUSH state, final player state, and replay semantics.

**Architecture:** Extend only `SemanticSolver::execute_plan_step_by_step()`. The straight-run scanner admits a closed-semantic `PUSH -> MOVE` boundary and records whether the completed physical run contains a PUSH; execution keeps the existing two logical state commits but uses PUSH motion classification for the single physical segment.

**Tech Stack:** C++11 subset for ARMCLANG V6.24, RT-Thread, Python `unittest` source-contract regressions, Keil MDK target `nor_sdram_zf_dtcm_v6`.

---

### Task 1: Record The Design

**Files:**
- Create: `docs/plans/2026-07-19-push-move-straight-run-merge-design.md`
- Create: `docs/plans/2026-07-19-push-move-straight-run-merge.md`

**Step 1: Check the design boundary**

Confirm that the design changes only executor admission and function-local metadata. It must not change maps, planning order, collision margins, profile values, PID values, or add a motion bypass.

**Step 2: Commit the design**

```powershell
git add docs/plans/2026-07-19-push-move-straight-run-merge-design.md `
        docs/plans/2026-07-19-push-move-straight-run-merge.md
git commit -m "docs(solver): plan push move straight-run merge"
```

Expected: one documentation-only commit.

### Task 2: Add Failing Executor Regressions

**Files:**
- Modify: `tests/test_fast_solve_verification.py:1142-1210`

**Step 1: Add the closed-boundary regression**

Add `test_semantic_push_move_merge_requires_closed_observation_state`. Extract the executor and require:

```python
self.assertRegex(
    body,
    r"plan\[left_index\]\.type\s*==\s*ActionType::PUSH.*?"
    r"plan\[right_index\]\.type\s*==\s*ActionType::MOVE.*?"
    r"semantic_observation_closed",
)
self.assertIn("cross_type_join_bypasses_pending_observation", body)
```

Also assert that the pending-point check only bypasses when that helper returns true. This proves open Semantic observation state still splits the run.

**Step 2: Add the physical classification regression**

Add `test_push_move_straight_run_keeps_push_motion_semantics`. Require function-local `straight_run_contains_push` metadata and a `motion_segment_contains_push` boolean used by:

- `MoveSegmentPreview::solver_action_class`;
- the LONG bucket decision;
- `semantic_execute_visual_guided_float(..., is_push, ...)`.

Retain assertions for `suppress_intermediate_capture`, ordered PUSH state update, and final player synchronization.

**Step 3: Prove both tests fail**

```powershell
python -m unittest `
  tests.test_fast_solve_verification.CaptureTests.test_semantic_push_move_merge_requires_closed_observation_state `
  tests.test_fast_solve_verification.CaptureTests.test_push_move_straight_run_keeps_push_motion_semantics -v
```

Expected: both fail because the PUSH-to-MOVE boundary and PUSH-containing run metadata are not explicit yet.

### Task 3: Implement The Symmetric Join

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp:15139-15640`

**Step 1: Make cross-type admission symmetric**

Keep the existing MOVE-to-PUSH marker. Extend `same_direction_cross_type_allowed()` so:

```cpp
if (plan[left_index].type == ActionType::PUSH &&
    plan[right_index].type == ActionType::MOVE) {
    return semantic_observation_closed;
}
```

Add `cross_type_join_bypasses_pending_observation(left_index, right_index)` returning true only for the verified MOVE-to-PUSH marker or a closed-semantic PUSH-to-MOVE boundary. In the straight-run loop, retain the pending-point break unless this helper returns true. Direction equality remains the final geometric gate.

**Step 2: Record PUSH semantics for each physical run**

Add a `SimpleVector<uint8_t> straight_run_contains_push` parallel to the existing run metadata. After finding `last_unit_end`, scan the run for any `ActionType::PUSH` and write the result to every logical action in that run.

**Step 3: Use PUSH classification without changing state targets**

At execution start derive:

```cpp
bool motion_segment_contains_push =
    straight_run_contains_push[run_start_index] != 0u;
```

Use it for preview action class, the LONG bucket condition, and the visual-guided `is_push` argument. Keep `motion_action`, `effective_action`, `state_target_pos`, push margin lookup, final offset and box update logic unchanged.

**Step 4: Update the changelog**

Top-insert a 2026-07-19 entry covering PUSH-to-MOVE admission, PUSH motion classification, preserved ordered state/replay semantics, tests/build evidence, and pending COM8 `map_0` acceptance.

### Task 4: Verify And Commit

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `tests/test_fast_solve_verification.py`

**Step 1: Run focused tests**

Run both new tests plus:

```powershell
python -m unittest `
  tests.test_fast_solve_verification.CaptureTests.test_executor_groups_straight_runs_across_move_and_push_types `
  tests.test_fast_solve_verification.CaptureTests.test_semantic_move_push_merge_requires_closed_observation_state `
  tests.test_fast_solve_verification.CaptureTests.test_merged_move_push_consumes_one_physical_action `
  tests.test_fast_solve_verification.CaptureTests.test_replay_accepts_one_merged_push_command -v
```

Expected: all pass.

**Step 2: Run the full source suite**

```powershell
python -m unittest tests.test_fast_solve_verification -v
```

Expected: only the currently documented parameter-guard baseline failure remains. Do not change motion values or stale expectations to make it green.

**Step 3: Complete the four-item project checklist**

- Decision values: same-direction closed PUSH-to-MOVE joins; all other boundaries retain their old result.
- Helper selection: a PUSH-containing physical run selects PUSH action class/bucket, with direction helper inputs unchanged.
- Global residue: all new metadata is function-local.
- Flow symmetry: MOVE-to-PUSH and PUSH-to-MOVE share the same straight-run execution, ordered state commit and one final replay capture.

**Step 4: Build Keil**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -b 'D:\Desktop\RTT1064V8\rt1064-sokoban-car-push-move-merge\Project\MDK\RT106X.uvprojx' `
  -t 'nor_sdram_zf_dtcm_v6' -j0
```

Expected: ARMCLANG V6.24, `0 Error(s), 0 Warning(s)`.

**Step 5: Verify file boundaries and commit**

```powershell
git diff --check
git diff -- Project/CODE/maps.h Project/CODE/motion_model.h `
  Project/CODE/motion_parameter_defaults.h Project/CODE/project_compile_switches.h `
  Project/CODE/serial_uart.h
git add CHANGELOG.md Project/CODE/semantic_solver_port.cpp tests/test_fast_solve_verification.py
git commit -m "feat(solver): merge same-direction push move runs"
```

Expected: the implementation commit contains only executor code, tests and changelog. `map_0` board validation remains pending user COM8 evidence.

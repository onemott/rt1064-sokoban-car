# Solver SDBG Solve Result Fix Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Repair the `map_3` Semantic dry-run regression and make solver success or failure explicit and consistent across SDBG, formal workers, path transmission, and manual `FINISHED` state.

**Architecture:** Keep 方案 A's two narrow correctness fixes: SDBG dry-run must start from the parsed map player cell, while formal solves retain the existing live-pose projection; Semantic observation planning must rank reachable and blocked objects in separate distance-ordered buckets so a nearer blocked object cannot hide a reachable one. Then introduce a value-returning `SolveResult` contract, propagate it through all four callers, suppress partial path transmission on failure, and separate SDBG thread completion from successful solving without restoring the obsolete whole-solve global flag.

**Tech Stack:** RT1064, RT-Thread, C++11/ARMCLANG V6.24, Keil MDK, FinSH/MSH SDBG, Python `unittest` source-contract regressions.

---

## Baseline, Scope, And Invariants

- Worktree: `D:\Desktop\RTT1064V8\rt1064-sokoban-car-solver-sdbg-result-fix`
- Branch: `codex/solver-sdbg-result-fix`
- Base: `b9fd38cf26ed4f8f61a7c7708cd97abaa60ec6c8`
- Exactly three implementation commits are planned. This plan file is staged with Commit 1, so it does not create a fourth commit.
- Allowed source files: `Project/CODE/semantic_solver_port.cpp`, `Project/CODE/semantic_solver_port.h`, `Project/CODE/solver_debug.cpp`, `tests/test_fast_solve_verification.py`, `CHANGELOG.md`, and this plan.
- Do not edit or stage `Project/CODE/maps.h`, `Project/CODE/motion_model.h`, `Project/CODE/motion_parameter_defaults.h`, any PID/profile/correction/MAX value, or any other motion parameter.
- The live `main` worktree has user-owned changes in those three forbidden files. Preserve them in place and do not copy them into this isolated branch.
- Do not change `execute_plan_step_by_step()`, `MoveSegmentPreview`, collision-margin merge rules, or the existing same-direction MOVE/PUSH grouping. Formal Classic/Semantic/Bomb still share the same executor; the existing regressions `test_executor_groups_straight_runs_across_move_and_push_types` and `test_replay_accepts_one_merged_push_command` must remain unchanged and passing.
- Do not add an ungated `rt_kprintf`, `printf`, UART trace, or log-only calculation. SDBG output remains under `SDBG_ENABLED`; any new formal runtime diagnostic uses `LOG_I(...)` or an existing fault/manual-state channel.
- Do not reintroduce historical `g_omv_solver_exec_failed`. `SolveResult` is returned directly by each `SemanticSolver` instance.
- The agent may run host source tests and Keil builds. Per project rules, the agent does not generate or run vehicle scripts/simulations; the user flashes the board, runs the `map_3` SDBG commands, and supplies the COM8 log.

### Known test baseline

Before implementation, run:

```powershell
python -m unittest tests.test_fast_solve_verification -v
```

Current isolated-worktree result is `Ran 105 tests`, with 103 passing and these two unrelated failures:

1. `test_fast_solve_build_enables_sdbg`: the branch base has `SDBG_ENABLED=1`, while the live `main` worktree has the user's uncommitted `SDBG_ENABLED=0` selection.
2. `test_latest_user_motion_corrections_are_preserved`: its hard-coded correction expectation already differs from the checked-out parameter bank.

Do not modify parameters or those unrelated expectations in this work. Each commit must pass its new targeted tests, and the full command must add no failure beyond these same two baseline failures.

### `SolveResult` contract

```cpp
enum class SolveResult {
    SUCCESS = 0,
    FAILED
};
```

- `SUCCESS`: Phase 2 completed with no pending task; dry-run reached its normal Phase 3 skip; or the formal path reached the currently accepted Phase 3/handoff policy.
- The configured final-level `MAX_AUTO_RUN_LIMIT` stop remains `SUCCESS`: the level has completed, and only the next departure is intentionally suppressed. Keep its existing stop/error side effects and stage text unchanged.
- With `ENABLE_RETURN_RECHECK_COMPENSATION=0`, preserve the current one-shot policy: a non-`REACHED` dock result may still complete the level and therefore remains `SUCCESS`.
- `FAILED`: invalid grid, manual pause failure, invalid/unreachable observation with no successful recovery, ID/closure failure, action execution failure, Classic/Semantic Phase 2 failure, remaining pending tasks, Phase 3 recenter/recheck failure, or any other existing abort path before accepted completion.
- `SemanticSolver::solve()` always retains the existing exit recenter cleanup. Cleanup failure downgrades `SUCCESS` to `FAILED`; cleanup success never upgrades an already failed core solve.

### Caller result matrix

| Caller | `SUCCESS` | `FAILED` |
|---|---|---|
| Debug `semantic_solve_entry` | report success inside the existing SDBG gate | report failure inside the existing SDBG gate |
| WiFi path worker `openmv_path_wifi_thread_entry` | call `wifi_send_path(path)` | do not send a partial path |
| Formal OpenMV worker `openmv_path_thread_entry` | mark send-path fault breadcrumb, call `openmv_send_path`, set manual `FINISHED` when applicable | no path send; set manual `ERROR` when the state was `RUNNING` |
| SDBG worker `dbg_solve_thread_entry` | `finished=1`, `solved=1`, replay inspectable | `finished=1`, `solved=0`, partial replay still inspectable |

### Commit sequence

1. `fix(sdbg): isolate dry-run start pose`
2. `fix(solver): prefer reachable semantic observations`
3. `refactor(solver): propagate explicit solve result`

Do not squash these commits. Each isolates one behavioral cause and is independently revertible.

---

### Task 1: Isolate SDBG Dry-Run Start Pose

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp:16855-16875`
- Modify: `tests/test_fast_solve_verification.py`
- Create and stage: `docs/plans/2026-07-18-solver-sdbg-solve-result-fix.md`

**Step 1: Add a small braced-block test helper**

Add a test-only helper near the existing Python helpers so a source test can distinguish the `dry_run` body from its `else` body instead of relying on a greedy regex:

```python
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
```

**Step 2: Write the failing dry-run pose-isolation test**

Add this regression to `CaptureTests`:

```python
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
    self.assertIn("motion_pose_project_grid", live_block)
    self.assertLess(
        live_block.index("verify_position_with_openmv"),
        live_block.index("motion_pose_project_grid"),
    )
```

**Step 3: Run the targeted test and prove the current bug**

```powershell
python -m unittest tests.test_fast_solve_verification.CaptureTests.test_sdbg_dry_run_never_projects_live_motion_pose -v
```

Expected before the fix: `FAIL` because `motion_pose_project_grid()` is outside the live-only `else` block.

**Step 4: Move the existing projection block inside `!dry_run`**

Keep the live ordering and statements byte-for-byte except for indentation/scope:

```cpp
if (dry_run) {
    if (debug_stats) SDBG_LOG("[SOLVER] dry_run: skip initial verify\n");
} else {
    PRINT_MSG("Checking Initial Position...\n");
    verify_position_with_openmv(player.x, player.y);

    int new_row = player.x;
    int new_col = player.y;
    int pose_project_ok = motion_pose_project_grid(&new_row, &new_col);
    SDBG_LOG("[PHASE0 STARTPOSE] solver_before=(%d,%d) proj_ok=%d obs_proj=(%d,%d)\n",
             player.x + 1, player.y + 1,
             pose_project_ok ? 1 : 0,
             new_row + 1, new_col + 1);

    if (new_col != player.y || new_row != player.x) {
        PRINT_MSG("Correction: (%d,%d)->(%d,%d)\n",
                  player.x, player.y, new_row, new_col);
        player.x = new_row;
        player.y = new_col;
        solver_current_row = player.x + 1;
        solver_current_col = player.y + 1;
    }
}
stage_done("init");
```

This intentionally removes the `[PHASE0 STARTPOSE]` calculation/log from dry-run. It does not alter formal pose verification, projection, correction, or solver-to-motion coordinate synchronization.

**Step 5: Run targeted and full source tests**

```powershell
python -m unittest tests.test_fast_solve_verification.CaptureTests.test_sdbg_dry_run_never_projects_live_motion_pose -v
python -m unittest tests.test_fast_solve_verification -v
```

Expected: the new test passes; the full suite has only the two recorded baseline failures.

**Step 6: Perform the project four-item checklist before Commit 1**

- [ ] Decision values: dry-run `player` remains the map-parsed 0-based cell; live `new_row/new_col` retain their existing physical meaning and update order.
- [ ] Helper selection: `verify_position_with_openmv()` still precedes `motion_pose_project_grid()` for live runs; no profile/bucket/direction helper changed.
- [ ] Global residue: dry-run no longer writes `solver_current_row/solver_current_col` from a stale live observer projection; live correction writes are unchanged.
- [ ] Flow symmetry: Classic/Semantic/Bomb continue through the same post-init phase structure; only the dry-run hardware boundary changes.

**Step 7: Rebuild the only Keil target for Commit 1**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -b 'D:\Desktop\RTT1064V8\rt1064-sokoban-car-solver-sdbg-result-fix\Project\MDK\RT106X.uvprojx' `
  -t 'nor_sdram_zf_dtcm_v6' -j0
```

Expected: `Project/MDK/Objects/RT106X.build_log.htm` reports ARMCLANG V6.24, `0 Error(s), 0 Warning(s)`.

**Step 8: Check and commit only Task 1**

```powershell
git -c core.whitespace=cr-at-eol diff --check
git diff -- Project/CODE/motion_model.h Project/CODE/motion_parameter_defaults.h
git add docs/plans/2026-07-18-solver-sdbg-solve-result-fix.md Project/CODE/semantic_solver_port.cpp tests/test_fast_solve_verification.py
git commit -m "fix(sdbg): isolate dry-run start pose"
```

Expected: forbidden motion-file diff is empty and Commit 1 contains only the plan, pose-scope fix, and its regression.

---

### Task 2: Prefer Reachable Semantic Observations

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp:6553-6600`
- Modify: `Project/CODE/semantic_solver_port.cpp:6959-7046`
- Modify: `tests/test_fast_solve_verification.py:291`
- Verify: `tests/test_fast_solve_verification.py:527`

**Step 1: Write a failing reachable-priority source regression**

Extract `plan_next_semantic_observation()` as the surrounding tests already do, then assert two explicit buckets and reachable-first fallback:

```python
def test_semantic_observation_prefers_reachable_bucket_before_blocked_fallback(self):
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
    self.assertIsNotNone(planner)
    body = planner.group(0)

    for token in (
        "best_reachable_plan",
        "best_blocked_plan",
        "has_best_reachable",
        "has_best_blocked",
        "candidate.reachable",
    ):
        self.assertIn(token, body)
    self.assertLess(
        body.index("if (has_best_reachable)"),
        body.index("if (has_best_blocked)"),
    )
```

**Step 2: Run the targeted test and prove the current single-bucket bug**

```powershell
python -m unittest tests.test_fast_solve_verification.CaptureTests.test_semantic_observation_prefers_reachable_bucket_before_blocked_fallback -v
```

Expected before the fix: `FAIL` because the planner has only `best_plan/has_best`, allowing a closer blocked object to replace a reachable object.

**Step 3: Make candidate reachability explicit in the builder**

At the start of `find_best_observation_plan_for_target()`, initialize the output contract before path search:

```cpp
candidate->reachable = false;
```

Keep `candidate->object_path_cost = object_cost;` before `find_best_observation_path()`. A failed observation-path search must therefore return `false` while retaining car-to-object distance for blocked fallback ranking.

**Step 4: Replace the single best plan with two distance-ranked buckets**

Use strict `<` inside each bucket so equal-cost ties keep existing parse order (active boxes first, then available targets):

```cpp
ObservationPlan best_reachable_plan;
ObservationPlan best_blocked_plan;
bool has_best_reachable = false;
bool has_best_blocked = false;

auto consider_plan = [&](const ObservationPlan& candidate) {
    ObservationPlan* incumbent = candidate.reachable
        ? &best_reachable_plan
        : &best_blocked_plan;
    bool* has_incumbent = candidate.reachable
        ? &has_best_reachable
        : &has_best_blocked;
    if (!*has_incumbent ||
        candidate.object_path_cost < incumbent->object_path_cost) {
        *incumbent = candidate;
        *has_incumbent = true;
    }
};
```

After each box/target candidate is built, call `consider_plan(candidate)`. Return in this exact order:

```cpp
if (has_best_reachable) {
    *plan = best_reachable_plan;
    return true;
}
if (has_best_blocked) {
    *plan = best_blocked_plan;
    return true;
}
```

Do not change retry exhaustion, `semantic_find_current_observation()`, closure inference, bomb evaluation, or the downstream `!plan.reachable` unblock path.

**Step 5: Update the existing distance-only assertion without weakening it**

Keep `test_observation_object_selection_uses_only_car_to_object_distance` checking that bucket ranking uses only `object_path_cost`; replace its old single-incumbent string assertion with assertions for the strict comparison inside `consider_plan`. Keep `test_blocked_observation_candidates_keep_car_to_object_distance` unchanged except, if useful, also assert that `candidate->reachable = false;` appears before path search.

**Step 6: Run the focused Semantic selection regressions**

```powershell
python -m unittest `
  tests.test_fast_solve_verification.CaptureTests.test_semantic_observation_prefers_reachable_bucket_before_blocked_fallback `
  tests.test_fast_solve_verification.CaptureTests.test_observation_object_selection_uses_only_car_to_object_distance `
  tests.test_fast_solve_verification.CaptureTests.test_blocked_observation_candidates_keep_car_to_object_distance `
  tests.test_fast_solve_verification.CaptureTests.test_observation_retry_exhaustion_does_not_starve_other_candidates -v
```

Expected: all focused tests pass.

**Step 7: Run full source tests and merge-preservation regressions**

```powershell
python -m unittest tests.test_fast_solve_verification -v
```

Expected: no failure beyond the two recorded baseline failures. In particular, the existing same-direction MOVE/PUSH grouping and replay acceptance tests remain passing.

**Step 8: Perform the project four-item checklist before Commit 2**

- [ ] Decision values: both buckets compare the same car-to-object grid distance; observation-path cost, retry penalty, map number, and semantic ID do not enter object ranking.
- [ ] Helper selection: `find_best_observation_plan_for_target()` and the existing blocked/unblock helpers receive the same player, object, and obstacle inputs as before.
- [ ] Global residue: all bucket state is function-local; no new cross-thread/global state exists.
- [ ] Flow symmetry: boxes and targets pass through the same `consider_plan`; reachable always returns before blocked, while blocked remains available to existing bomb-unblock planning.

**Step 9: Rebuild the only Keil target for Commit 2**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -b 'D:\Desktop\RTT1064V8\rt1064-sokoban-car-solver-sdbg-result-fix\Project\MDK\RT106X.uvprojx' `
  -t 'nor_sdram_zf_dtcm_v6' -j0
```

Expected: ARMCLANG V6.24, `0 Error(s), 0 Warning(s)`.

**Step 10: Check and commit only Task 2**

```powershell
git -c core.whitespace=cr-at-eol diff --check
git diff -- Project/CODE/motion_model.h Project/CODE/motion_parameter_defaults.h
git add Project/CODE/semantic_solver_port.cpp tests/test_fast_solve_verification.py
git commit -m "fix(solver): prefer reachable semantic observations"
```

Expected: Commit 2 contains only observation selection and its regressions.

---

### Task 3: Propagate Explicit Solve Result End To End

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h:587,671`
- Modify: `Project/CODE/semantic_solver_port.cpp:16779-18324`
- Modify: `Project/CODE/semantic_solver_port.cpp:18330-18360`
- Modify: `Project/CODE/semantic_solver_port.cpp:18509-18580`
- Modify: `Project/CODE/solver_debug.cpp:34-39,640-680,717-745,835-890,950-1245`
- Modify: `tests/test_fast_solve_verification.py`
- Modify: `CHANGELOG.md`

**Step 1: Write failing source-contract tests**

Add focused tests for all four requirements:

1. `test_solver_exposes_and_returns_explicit_solve_result`
   - header contains `enum class SolveResult`, `SolveResult solve();`, and `SolveResult solve_impl();`;
   - source contains no historical `g_omv_solver_exec_failed`;
   - the exit-cleanup wrapper returns the core result unless cleanup fails, and cleanup failure returns `SolveResult::FAILED`.
2. `test_all_solver_callers_consume_solve_result`
   - debug entry, WiFi worker, formal worker, and SDBG worker assign the return value;
   - there is no remaining bare `solver.solve();` or `solver->solve();` call.
3. `test_formal_workers_send_path_and_finish_only_on_success`
   - `wifi_send_path` and `openmv_send_path` occur inside a `SolveResult::SUCCESS` branch;
   - manual `FINISHED` occurs only inside success;
   - failed formal solve can set manual `ERROR` and never executes the send-path branch.
4. `test_sdbg_separates_finished_from_solved_and_keeps_failed_replay`
   - `dbg_finished` and `dbg_solved` are separate;
   - replay command gates use `dbg_finished`;
   - AI header still emits `solved` from `dbg_solved`;
   - the existing prefix is retained and `result=%s` is appended.

Use the existing function-extraction pattern in this test module. Keep assertions structural and local to each worker; do not merely count `SolveResult` tokens across the whole file.

**Step 2: Run the new tests and prove the void-contract failure**

```powershell
python -m unittest `
  tests.test_fast_solve_verification.CaptureTests.test_solver_exposes_and_returns_explicit_solve_result `
  tests.test_fast_solve_verification.CaptureTests.test_all_solver_callers_consume_solve_result `
  tests.test_fast_solve_verification.CaptureTests.test_formal_workers_send_path_and_finish_only_on_success `
  tests.test_fast_solve_verification.CaptureTests.test_sdbg_separates_finished_from_solved_and_keeps_failed_replay -v
```

Expected before the fix: all four fail against `void solve()` and unconditional path/state handling.

**Step 3: Add the enum and change both solver signatures**

In `semantic_solver_port.h`, place `SolveResult` near the other solver result types and change:

```cpp
SolveResult solve();
...
SolveResult solve_impl();
```

Do not add a global result flag or public mutable status field.

**Step 4: Convert grid and Phase 0 top-level exits**

Change the invalid-grid exit and existing Phase 0/manual/observation abort exits to `return SolveResult::FAILED;`. Leave their logs, stage markers, buzzers, and cleanup state unchanged.

**Step 5: Convert PreID and Phase 1 top-level exits**

Change PreID, closure, ID, unreachable-object, invalid-pose, retry, and observation-execution abort exits to `FAILED`. Preserve the existing blocked-candidate recovery before the final unreachable abort.

**Step 6: Convert Classic and Semantic Phase 2 top-level exits**

Change Classic solve failure, mapping/closure failure, action execution failure, stuck state, and remaining-task exits to `FAILED`. Do not change task selection, MOVE/PUSH grouping, bomb arbitration, or buffer fallback.

**Step 7: Convert Phase 3 exits and add explicit success returns**

- pending-recenter absorb/flush or return-recheck failure: `FAILED`;
- normal dry-run Phase 3 skip: `SUCCESS`;
- configured final-level limit after completed Phase 2/accepted Phase 3: `SUCCESS`;
- normal fall-through after handoff setup: add `return SolveResult::SUCCESS;`.

Preserve the existing one-shot dock acceptance policy and all level-transition side effects.

**Step 8: Audit local lambdas before compiling**

Do not mechanically alter `return;` statements belonging to local void lambdas such as `print_dry_run_timing`. Search the completed function and inspect every remaining bare return in context.

Preserve all existing logs, buzzer behavior, stage markers, path planning, motion calls, and level-transition side effects.

**Step 9: Make `solve()` preserve core failure and downgrade cleanup failure**

Implement the wrapper with this result flow:

```cpp
SolveResult SemanticSolver::solve() {
    SolveResult result = solve_impl();

    if (!pending_margin_recenter_valid) {
        return result;
    }
    if (pending_margin_recenter_flush_failed) {
        solver_log("Margin recenter exit cleanup already failed; pending retained at (%d,%d)",
                   pending_margin_recenter_center.x + 1,
                   pending_margin_recenter_center.y + 1);
        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL);
        return SolveResult::FAILED;
    }
    if (!flush_pending_collision_margin_recenter("solve_exit")) {
        solver_log("Margin recenter exit cleanup failed; pending retained at (%d,%d)",
                   pending_margin_recenter_center.x + 1,
                   pending_margin_recenter_center.y + 1);
        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL);
        return SolveResult::FAILED;
    }
    return result;
}
```

**Step 10: Update the debug and WiFi callers**

- `semantic_solve_entry`: store the returned `SolveResult` and report `SUCCESS/FAILED` only through the existing SDBG/debug gate.
- `openmv_path_wifi_thread_entry`: call `wifi_send_path(path)` only when the result is `SUCCESS`; on failure, use at most a gated `LOG_I(...)` diagnostic and still destroy/free the solver and clear `openmv_path_busy`.

Allocation and mutex cleanup must stay symmetric on both result branches.

**Step 11: Update the formal OpenMV worker**

Keep `FAULT_BC_OMVPATH_SOLVE_RETURN` after every returned solve. Then branch:

```cpp
if (solve_result == SolveResult::SUCCESS) {
    fault_monitor_mark(FAULT_BC_OMVPATH_SEND_PATH, "omvpath_send_path");
    openmv_send_path(path, solver->rows);
    if (g_manual_debug_enabled &&
        g_manual_debug_state == SEMANTIC_MANUAL_STATE_RUNNING) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_FINISHED,
                                  "solver succeeded");
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
    }
} else {
    LOG_I("[OMVPATH] solve failed; path suppressed");
    if (g_manual_debug_enabled &&
        g_manual_debug_state == SEMANTIC_MANUAL_STATE_RUNNING) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR,
                                  "solver failed");
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
    }
}
```

Do not send an empty or partial UART path on failure. Do not mark `FAULT_BC_OMVPATH_SEND_PATH` on failure.

**Step 12: Separate SDBG completion from success**

Add `dbg_finished` beside `dbg_solved`. After `solve()` returns:

```cpp
SolveResult solve_result = solver->solve();
...
dbg_finished = true;
dbg_solved = (solve_result == SolveResult::SUCCESS);
dbg_solving = false;
...
rt_kprintf("[SDBG] Solve ended. Replay frames: %d, moves: %d result=%s\n",
           dbg_frame_count,
           (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0,
           dbg_solved ? "SUCCESS" : "FAILED");
```

The exact prefix `[SDBG] Solve ended. Replay frames: ..., moves: ...` must remain unchanged so `sdbg_capture.py` and `analyze_sdbg_comparison.py` continue matching it.

Use `dbg_finished` for replay availability in `dbg_get_current_frame`, render/step/back/auto/reset/info positioning, and the `sdbg_ai` completion gate. Keep `dbg_solved` only for result reporting, including `solved=%d` in the schema-v2 AI header. Add a clear `Finished` line to `sdbg_info` if needed; a failed completed run must allow `sdbg_ai all` and emit `solved=0`.

Reset both flags on map load and before a new solve. Allocation/thread-start failure leaves `finished=0`, because no solve returned.

**Step 13: Verify capture-tool compatibility without changing its schema**

Run the existing parser/invariant tests plus the new SDBG contract test:

```powershell
python -m unittest `
  tests.test_fast_solve_verification.CaptureTests.test_complete_replay_requires_solved_untruncated_contiguous_steps `
  tests.test_fast_solve_verification.CaptureTests.test_firmware_v2_header_fits_the_rt_kprintf_line_buffer `
  tests.test_fast_solve_verification.CaptureTests.test_detects_abnormal_solver_markers `
  tests.test_fast_solve_verification.CaptureTests.test_sdbg_separates_finished_from_solved_and_keeps_failed_replay -v
```

Expected: the existing `solved=0` fail-closed behavior remains; no `sdbg_capture.py`, verifier schema, or analyzer regex change is required.

**Step 14: Audit every caller and every result exit**

```powershell
rg -n "solver(-?>|\.)solve\(\)" Project/CODE/semantic_solver_port.cpp Project/CODE/solver_debug.cpp
rg -n "void SemanticSolver::solve|void solve\(\)|void solve_impl" Project/CODE/semantic_solver_port.cpp Project/CODE/semantic_solver_port.h
rg -n "g_omv_solver_exec_failed" Project/CODE
rg -n "dbg_(finished|solved)" Project/CODE/solver_debug.cpp
```

Expected:

- exactly four caller locations consume a return value;
- no void solver declaration/definition;
- no obsolete global flag;
- `dbg_solved` does not gate failed replay inspection.

**Step 15: Update `CHANGELOG.md` without overstating board acceptance**

Top-insert a 2026-07-18 entry covering:

- SDBG dry-run no longer imports live `PoseObserver` grid state;
- Semantic observation selection prefers reachable distance-ranked candidates and retains blocked fallback;
- explicit `SolveResult` suppresses partial formal path sends and false manual `FINISHED`;
- SDBG finished/solved split and compatible result suffix;
- source-test and Keil evidence;
- `map_3` board status as `pending user COM8 validation` until the user supplies the log.

Do not claim physical acceptance from source tests or compilation.

**Step 16: Run the targeted and full Python verification**

```powershell
python -m unittest tests.test_fast_solve_verification -v
```

Expected in this isolated worktree: every new test passes and only the two documented baseline failures remain. Record the exact totals in the changelog/build evidence; do not edit motion parameters or stale parameter assertions to make this command green.

**Step 17: Perform the project four-item checklist before Commit 3**

- [ ] Decision values: every existing abort returns `FAILED`; dry-run completion, accepted one-shot completion, final configured level, and normal fall-through return `SUCCESS`.
- [ ] Helper selection: no motion/profile/bucket/direction/virtual-heading helper or executor call changed; only caller control after `solve()` changes.
- [ ] Global residue: no whole-solve global flag; SDBG flags reset on load/start, manual pause mode clears on both formal result branches, and `openmv_path_busy` clears on all worker exits.
- [ ] Flow symmetry: debug, WiFi, formal OpenMV, and SDBG callers all consume the same enum; formal path send/`FINISHED` share one success branch, while failure consistently suppresses path and exposes error/replay state.

**Step 18: Rebuild the only Keil target with SDBG compiled in**

Run from the isolated worktree:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -b 'D:\Desktop\RTT1064V8\rt1064-sokoban-car-solver-sdbg-result-fix\Project\MDK\RT106X.uvprojx' `
  -t 'nor_sdram_zf_dtcm_v6' -j0
```

Verify `Project/MDK/Objects/RT106X.build_log.htm` reports ARMCLANG V6.24 and exactly `0 Error(s), 0 Warning(s)`. The branch baseline has `SDBG_ENABLED=1`, so this build compiles `solver_debug.cpp` and all SDBG result code.

**Step 19: Verify the formal SDBG-off compile gate without committing the switch**

Temporarily change only the structural `SDBG_ENABLED` default from `1` to `0` in the isolated worktree, rebuild the same `nor_sdram_zf_dtcm_v6` target, require `0 Error(s), 0 Warning(s)`, then restore the branch's original `1` value. This is a compile-gate check, not a motion parameter edit.

After restoration:

```powershell
git diff -- Project/CODE/maps.h
```

Expected: empty. Do not stage `maps.h`; the live `main` user's `SDBG_ENABLED=0` edit remains untouched in its own worktree.

**Step 20: Check and create Commit 3**

```powershell
git -c core.whitespace=cr-at-eol diff --check
git diff -- Project/CODE/maps.h Project/CODE/motion_model.h Project/CODE/motion_parameter_defaults.h
git add Project/CODE/semantic_solver_port.h Project/CODE/semantic_solver_port.cpp Project/CODE/solver_debug.cpp tests/test_fast_solve_verification.py CHANGELOG.md
git commit -m "refactor(solver): propagate explicit solve result"
```

Expected: forbidden-file diff is empty and this is the third and final implementation commit.

---

## Final Verification And User `map_3` Regression

**Step 1: Verify the exact three-commit series and tree state**

```powershell
git log --oneline --reverse b9fd38cf26ed4f8f61a7c7708cd97abaa60ec6c8..HEAD
git status --porcelain=v2 --branch
git diff --stat b9fd38cf26ed4f8f61a7c7708cd97abaa60ec6c8..HEAD
git diff b9fd38cf26ed4f8f61a7c7708cd97abaa60ec6c8..HEAD -- Project/CODE/maps.h Project/CODE/motion_model.h Project/CODE/motion_parameter_defaults.h
```

Expected: exactly the three planned commits, clean feature worktree, and no forbidden motion/config diff.

**Step 2: User flashes the SDBG-enabled `nor_sdram_zf_dtcm_v6` image**

The user verifies the live serial port first (normally COM8), confirms the `msh >` shell, and runs manually:

```text
sdbg_load 3
sdbg_solve
sdbg_info
sdbg_ai all
```

The agent does not run a vehicle script or simulation.

**Step 3: Accept `map_3` only with all of these board facts**

- Initial replay/player remains the map value `g0=(5,14)`; dry-run does not correct it to a live observer cell such as `(5,4)`.
- No `P1 unreachable: box(5,4)` abort.
- Final line keeps the compatible prefix and ends with `result=SUCCESS`.
- `sdbg_info` reports `Finished: YES` and `Solved: YES`.
- `sdbg_ai all` is available and its schema-v2 header reports `solved=1`, `truncated=0`.
- Final replay has zero active boxes, no car/active-box overlap, no outer-wall removal, and no abnormal/fatal marker.
- Compare against the prior successful evidence at `docs/实验日志/20260712/code_fiiiiinal3 求解算法完整移植与 1x1-3x3 双爆炸半径验证/1x1/正式复验/4.txt`. Its 71 frames/70 moves are historical context, not a hard timing or frame-count acceptance threshold unless the canonical route is otherwise unchanged.

**Step 4: Exercise the failure-reporting path separately**

Use the current known failing/blocked case only if it can be reproduced safely. A completed failed SDBG run must show `result=FAILED`, allow `sdbg_ai all`, and emit `solved=0`. This validates diagnostics; it is not a solver-success acceptance case.

**Step 5: Keep baseline recapture separate from this repair**

Do not replace the formal `fast_solve` timing/canonical baseline merely because `map_3` passes. A new baseline requires a separately requested build/flash/capture/verification run with live port discovery, raw logs, canonical replay checks, and explicit acceptance. No tuning is performed in either activity.

## Done Criteria

- Three commits exist in the specified order and each is independently buildable/revertible.
- SDBG dry-run pose isolation and reachable-first Semantic observation selection are covered by failing-then-passing regressions.
- `SolveResult` reaches all four callers; exit cleanup can only preserve/downgrade result, never hide failure.
- Failed formal solves send no path and cannot set manual `FINISHED`.
- Failed completed SDBG solves preserve replay inspection with `solved=0` and a compatible `Solve ended` prefix.
- Both SDBG-on and formal SDBG-off `nor_sdram_zf_dtcm_v6` builds report ARMCLANG V6.24, `0 Error(s), 0 Warning(s)`.
- No motion parameter/config file is changed or staged by this work.
- User-supplied COM8 `map_3` evidence satisfies the listed physical SDBG acceptance conditions.

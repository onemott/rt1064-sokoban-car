# Any-Angle Terminal Merge Fix Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Keep the one-grid axial terminal safety proof while preventing safe collinear approaches from becoming artificial stops or losing to longer diagonal routes.

**Architecture:** Retain the dynamic visibility graph, swept expanded-cell collision model, pending-observation boundaries, and simulated PUSH/EXPLODE occupancy. Extend route labels with literal direction-change counting and the current physical segment origin, use one shared terminal-merge predicate for scoring and reconstruction, and rank `(turns, length_cm, physical_segments, waypoint_count)` including the following PUSH direction.

**Tech Stack:** ARMClang-compatible C++, RT-Thread `SimpleVector` and solver allocator, Python behavior/source regressions, Keil MDK ARMCLANG V6.24.

---

### Task 1: Lock the reported route and scoring contract

**Files:**
- Modify: `tests/test_fast_solve_verification.py`

**Step 1:** Add a pure-Python terminal-route model for the 1-based geometry car `(11,14)`, stand `(8,14)`, box `(8,13)`, wall `(9,13)`, and a following left PUSH.

**Step 2:** Assert that the axial route through `(9,14)` has one turn and 60 cm MOVE distance, the route through `(8,15)` has one turn and about 83.25 cm MOVE distance, and turn-first/distance-second selection chooses the axial route.

**Step 3:** Add source-contract assertions requiring `turns` before stable length and requiring terminal continuation to use a conditional full-chord sweep instead of `terminal != from` as an unconditional restart.

**Step 4:** Run the focused tests and require failure against `main@4aaa421`.

### Task 2: Separate axial proof points from hard stops

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h` only if the function contract changes

**Step 1:** Add literal turn counting to `AnyAngleRouteScore`; keep physical segments as a tertiary executable tie-break.

**Step 2:** Carry the current physical segment origin in each directed-edge label/frontier/goal so terminal scoring can validate the exact merged chord that execution would emit.

**Step 3:** For every one-grid axial approach candidate `P`, classify `P -> target` as a continued segment only when its direction equals the incoming direction, the complete segment-origin-to-target chord passes `swept_move_segment_clear()`, and it crosses no pending observation point.

**Step 4:** Count a new physical segment and mark `P` with `SAFE_ANY_ANGLE_STOP_AFTER` only when the terminal leg cannot safely continue the existing physical segment. A direction change remains an ordinary segment boundary; a same-direction unsafe chord remains a hard stop.

**Step 5:** Include the following PUSH direction in turn and segment scoring without changing PUSH state transitions or action type.

### Task 3: Keep scorer and emitter equivalent

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `tests/test_fast_solve_verification.py`

**Step 1:** Store the selected terminal stop decision in `AnyAngleGoal` and apply that exact decision during path reconstruction.

**Step 2:** Preserve existing `append_compressed_path()` full-chord sweep checks, mandatory observation stops, and executor `SAFE_ANY_ANGLE_STOP_AFTER` handling.

**Step 3:** Verify ordinary collinear MOVE nodes still compress, unsafe interior corner contact still forces a split, and same-direction terminal MOVE -> PUSH still becomes one physical command.

### Task 4: Synchronize documentation and regression coverage

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `CHANGELOG.md`
- Modify: `tests/test_fast_solve_verification.py`

**Step 1:** Correct the switch comment to the actual tuple: turns first, distance second, physical segments and waypoints as deterministic tertiary keys.

**Step 2:** Add regression coverage for the reported case, the prior `(4,13) -> (2,7) -> (2,6)` corner-safe approach, the `(6,13)` wall/box detour, mandatory observations, unsafe collinear full-chord merging, and macro-off legacy selection.

**Step 3:** Record the fixed behavior and board-validation boundary in `CHANGELOG.md` without claiming real-car acceptance.

### Task 5: Verify both compile-time paths

**Files:**
- Verify: `Project/CODE/semantic_solver_port.cpp`
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run focused tests, then `python -m pytest -q`; require all current-baseline tests to pass in the clean worktree.

**Step 2:** Run `git diff --check` and inspect the complete diff.

**Step 3:** Full-build `nor_sdram_zf_dtcm_v6` with `DIAGONAL_MOVE_ENABLED=1`; require `0 Error(s), 0 Warning(s)` and record program size.

**Step 4:** Temporarily switch only `DIAGONAL_MOVE_ENABLED` to `0`, full-build the same target, require `0 Error(s), 0 Warning(s)`, then restore `1` and confirm no temporary diff remains.

**Step 5:** Complete the four-item project audit: decision values, helper selection, global residue, and shared Classic/Semantic/Bomb executor symmetry.

### Task 6: Commit without integration

**Files:**
- Commit only the reviewed worktree changes.

**Step 1:** Commit implementation, tests, changelog, and plan on `codex/fix-any-angle-terminal-merge`.

**Step 2:** Prove the worktree is clean and the branch is based on `main@4aaa421`.

**Step 3:** Confirm local `main` is unchanged, do not merge, and do not push. Wait for the user's explicit merge instruction.

## Implementation Evidence

- Clean `main@4aaa421` baseline: `96 passed / 20 failed`; the feature branch before
  refreshing stale source contracts had `97 passed / 20 failed`, with the same 20
  failures in both checkouts.
- Focused any-angle/terminal regressions: `13/13` passed.
- Complete Python suite: `117/117` passed.
- All 9 host C++ contract tests passed. The 6 self-contained `verify_*.ps1` source
  checks were GREEN; 3 target-entry log auditors require an external board-log
  `-Path`, and no suitable `[SDBG_AI]` log is stored in the repository.
- `DIAGONAL_MOVE_ENABLED=1` Keil full rebuild: `Code=549180, RO-data=44980,
  RW-data=1048, ZI-data=8926696`, `0 Error(s), 0 Warning(s)`.
- `DIAGONAL_MOVE_ENABLED=0` Keil full rebuild: `Code=531484, RO-data=44980,
  RW-data=1048, ZI-data=8926696`, `0 Error(s), 0 Warning(s)`; source restored to `1`.
- Final macro-on AXF SHA-256:
  `8D9292B6E3723A5BB3F69015CE6B167297260C86EC0CB05CCEE859879E723123`.
- `git diff --check` passed. These results prove host behavior contracts and firmware
  compilation; route clearance and continuous PUSH behavior still require user-owned
  board validation.

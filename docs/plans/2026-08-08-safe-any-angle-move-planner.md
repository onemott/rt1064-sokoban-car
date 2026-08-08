# Safe Any-Angle MOVE Planner Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Replace the two-stage axis-BFS/diagonal-patch chain with one collision-safe any-angle MOVE planner that minimizes direction changes first and physical distance second.

**Architecture:** Keep solver actions and `PUSH`/`EXPLODE` state transitions unchanged. Inside `execute_plan_step_by_step()`, replay dynamic box/bomb occupancy and replan each consecutive MOVE run over free grid-center nodes; a directed visibility-edge search compares `(turns, physical_length, segments)` and enforces a one-grid axial terminal leg whenever the destination touches a wall, active box, or bomb. Across mandatory observation stops, retain the best accumulated label for every arrival direction and collapse that frontier only at the final destination, making the score global over the full MOVE run.

**Tech Stack:** ARMClang C++ (no STL), RT-Thread SDRAM allocator, existing `SimpleVector`, Python source regressions, Keil MDK ARMCLANG V6.24.

---

### Task 1: Lock the required behavior with source regressions

**Files:**
- Modify: `tests/test_fast_solve_verification.py`

**Steps:**
1. Add assertions that the legacy `furthest_clear_on_chord`/`find_obstacle_approach_cell` patch chain is absent.
2. Assert that the unified planner uses simulated box/bomb occupancy, a swept AABB visibility predicate, axial terminal candidates, and a lexicographic route score ordered turns, length, segments.
3. Assert that `DIAGONAL_MOVE_ENABLED=0` retains the legacy axis path at the preprocessor boundary.
4. Run the focused tests and confirm they fail before implementation.

### Task 2: Implement exact swept-envelope visibility

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. Replace the centerline/supercover plus circular-distance approximation with a line-versus-open-expanded-cell AABB predicate.
2. Treat map exterior as blocked and validate both endpoints.
3. Pass the current simulated box and bomb arrays explicitly; never read stale member occupancy while rewriting a future MOVE run.
4. Preserve normal one-grid adjacency at endpoints while rejecting interior corner cutting.

### Task 3: Implement the turn-first any-angle search

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. Enumerate every currently free grid center as a node (maximum 12x16).
2. Represent search labels by directed visible edge so the next relaxation can count an actual direction change.
3. Compare routes lexicographically: fewer turns, then shorter physical distance using `GRID_X_UNIT/GRID_Y_UNIT`, then fewer segments, then stable row/column order.
4. At each required stop, carry one non-dominated accumulated route per outgoing direction into the next interval; never commit a locally shortest interval before its downstream turn cost is known.
5. Reconstruct the selected route through shared predecessor links; retain a required terminal approach point as an explicit final one-grid action boundary.
6. Reject edges that cross a required pending-observation stop.

### Task 4: Enforce safe terminal approach and protected boundaries

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. When the MOVE target is 4-neighbor adjacent to a wall, active box, or bomb, enumerate every free 4-neighbor `P` whose `P->B` leg is safe and axial.
2. Score complete routes including the final axial leg; do not use Manhattan-only candidate selection or hard-coded neighbor-order ties.
3. Split at pending semantic observation points rather than vetoing the whole run.
4. Preserve MOVE-reposition/final-offset protected legs by leaving any affected run on the verified legacy axis path.
5. Mark every mandatory approach/observation boundary so executor straight-run compaction cannot merge it away.

### Task 5: Replace the old two-pass integration

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

**Steps:**
1. Extend the existing dynamic replay in `reshape_move_runs_to_low_turns()` into the unified planner.
2. Remove `diagonal_segment_reposition_runs()`, chord-prefix fallback, local approach selection, and the straight-run diagonal re-merge branch.
3. Keep `PUSH`/`EXPLODE`, observation, collision-margin, replay capture, and physical execution semantics unchanged.
4. If no any-angle route exists, accept the original axis MOVE run only when there is no intermediate mandatory stop, the terminal is not obstacle-adjacent, and every segment passes the same swept-envelope check; otherwise fail safely.
5. Keep all new implementation and storage behind `#if DIAGONAL_MOVE_ENABLED`.

### Task 6: Verify and document

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `Project/CODE/project_compile_switches.h` (existing user change only)

**Steps:**
1. Run focused and full Python regression suites.
2. Run `git diff --check` and inspect the macro-off preprocessed/source boundary.
3. Build `nor_sdram_zf_dtcm_v6` with ARMCLANG V6.24 and require `0 Error(s), 0 Warning(s)` plus program size evidence.
4. Record source/build evidence and the board-validation boundary in `CHANGELOG.md`.
5. Complete the project four-item decision/helper/global/flow audit.
6. Commit implementation, plan, tests, documentation, and the user's `DIAGONAL_MOVE_ENABLED=1` change together on local `main`; do not push.

## Implementation evidence

- Focused source regressions: 6/6 passed.
- Full historical source suite: 126 tests, with 15 failures and 6 errors in stale pre-existing expectations unrelated to this planner.
- Keil ARMCLANG V6.24 full rebuilds:
  - `DIAGONAL_MOVE_ENABLED=1`: `Code=510668`, `RO-data=30096`, `RW-data=1052`, `ZI-data=8924132`, 0 errors, 0 warnings.
  - `DIAGONAL_MOVE_ENABLED=0`: `Code=496692`, `RO-data=30096`, `RW-data=1052`, `ZI-data=8924132`, 0 errors, 0 warnings.
- Final macro-on AXF SHA-256: `9F383BE123033C4C67BC0F584566745FA1F0481695ADC411B2030345E6C58703`.
- Board/COM8 route and clearance validation remains user-owned.

## Acceptance-case source proof

For `car (4,13), box (3,6), target (2,6), wall (4,8)`, the direct segment to
`(2,6)` enters the box's open Minkowski-expanded rectangle before reaching the
endpoint and is rejected. The segment to `(2,7)` stays outside both expanded
obstacles; its only box-corner contact is the endpoint, which is allowed so the
car can occupy the diagonally adjacent grid center. The protected final axial
leg is therefore `(2,7) -> (2,6)`. This is source/geometry evidence, not a
substitute for the user-owned board clearance test.

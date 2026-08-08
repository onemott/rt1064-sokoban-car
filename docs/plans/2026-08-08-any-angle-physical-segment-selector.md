# Any-Angle Physical Segment Selector Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Make `DIAGONAL_MOVE_ENABLED=1` rank safe routes by executable physical segments first and travel distance second, while preserving every collision, corner-clearance, and mandatory-observation-stop boundary.

**Architecture:** Keep the existing dynamic obstacle replay and visibility graph in `safe_any_angle_rebuild_move_runs()`, but replace geometric turn counting with a physical-segment score that matches `execute_plan_step_by_step()`. A physical segment continues only across collinear same-direction MOVE edges without `SAFE_ANY_ANGLE_STOP_AFTER`; the next PUSH direction participates in terminal scoring and a same-direction terminal MOVE -> PUSH is emitted as one physical command. Reconstructed MOVE waypoints are compressed only across those safe boundaries, and every two-leg replacement is swept again before emission because individually safe collinear legs do not prove their combined chord is safe.

**Tech Stack:** ARMCC-compatible C++ in `semantic_solver_port.cpp`, Python source-contract regression tests, Keil MDK ARMCLANG V6.24.

---

### Task 1: Lock the executable scoring contract with failing tests

**Files:**
- Modify: `tests/test_fast_solve_verification.py`

**Step 1:** Add source-contract tests requiring `physical_segments` to be the primary score, stable distance equivalence before tie-breaking, and terminal PUSH direction to be passed into MOVE-run rebuilding.

**Step 2:** Add tests requiring collinear waypoint compression to respect `SAFE_ANY_ANGLE_STOP_AFTER` and to rerun `swept_move_segment_clear()` plus pending-observation crossing checks.

**Step 3:** Add a small pure-Python score model for the `(6,13) -> (5,14)` family, proving fewer executable segments win even when their route is slightly longer, equal-distance split collinear edges do not win by float noise, and `(4,14) -> (5,14) -> PUSH` is one continuous down segment.

**Step 4:** Run `python -m unittest tests.test_fast_solve_verification -v`; expect the new tests to fail against `main@2b58809`.

### Task 2: Score paths by physical execution semantics

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

**Step 1:** Replace `turns/segments` with a primary `physical_segments` count and retain `length_cm` as the secondary key. Treat near-equal lengths as equal before deterministic tie-breaking.

**Step 2:** Carry each label's last executable direction and whether the route ended at a mandatory stop. Extending a route starts a new physical segment only when there is no current direction, the direction changes, or the previous boundary forces a stop.

**Step 3:** Pass the immediately following PUSH direction into the run planner. Charge the terminal PUSH as a new physical segment only when it cannot continue the last MOVE segment; never join across a mandatory observation stop.

**Step 4:** Preserve dynamic wall/box/bomb replay, expanded-body collision checks, no-corner-touch rules, and the one-cell axial terminal approach.

### Task 3: Emit the same segments the scorer selected

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Step 1:** Compress reconstructed same-direction collinear MOVE waypoints unless the earlier waypoint carries `SAFE_ANY_ANGLE_STOP_AFTER`.

**Step 2:** Before replacing two legs with one, rerun `swept_move_segment_clear()` and reject any segment crossing a pending observation cell.

**Step 3:** Update the executor's run scanner so a safe diagonal MOVE emitted by the planner remains one physical command. Require a same-direction terminal MOVE -> PUSH to target the PUSH result in one command, while mandatory observation/approach stops still break runs.

### Task 4: Verify, document, integrate, and publish

**Files:**
- Modify: `CHANGELOG.md`

**Step 1:** Run the focused tests, then the complete Python regression suite; require all tests to pass.

**Step 2:** Verify `DIAGONAL_MOVE_ENABLED=0` still excludes the new selector at the preprocessor boundary and run `git diff --check`.

**Step 3:** Full-build `Project/MDK/RT106X.uvprojx` in the isolated worktree with Keil; require `0 Error(s), 0 Warning(s)` in the build log.

**Step 4:** Review the project four-item checklist: decision values, helper selection, global residue, and five-path/control-flow symmetry.

**Step 5:** Commit implementation/tests/changelog, fast-forward local `main`, push `main`, and verify local `main`, `origin/main`, and live remote `main` resolve to the same commit with clean worktrees.

# Level Transition Completion Guards Implementation Plan

> **For Claude:** Execute this plan task-by-task in the isolated worktree.

**Goal:** Prevent level counters and automatic departure from advancing unless the active solver mode finishes its tasks and Phase 3 reaches the return dock.

**Architecture:** Propagate the existing Classic greedy result through `classic_solve_phase2()` into both `solve()` compile-time paths. Keep the existing optional return recheck behavior, but add a hard abort when one-shot return mode is active and the dock target was not reached.

**Tech Stack:** RT1064 firmware, C++98-compatible project code, RT-Thread logging, Keil/ARM toolchain.

---

### Task 1: Propagate Classic completion

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

1. Change `classic_solve_phase2()` from `void` to `bool`.
2. Return `true` for an already-complete Classic map and return the result of `classic_solve_greedy()` otherwise.
3. In both `SEM_INCREMENTAL_PAIRDRIVEN=1` and legacy call sites, abort `solve()` when Classic returns `false`.

### Task 2: Gate level completion on return arrival

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

1. Preserve the old compensation loop when `ENABLE_RETURN_RECHECK_COMPENSATION=1`.
2. When the macro is `0`, return immediately if the direct/final dock motion did not produce `MOVE_RESULT_REACHED`.
3. Confirm that `g_auto_run_count++` and `trigger_leave_start_zone()` are unreachable from that failure path.

### Task 3: Document and verify

**Files:**
- Modify: `CHANGELOG.md`

1. Record both completion guards and unchanged configuration values.
2. Run `git diff --check`.
3. Search both Classic call sites, both return-recheck preprocessor branches, and all writes to `g_auto_run_count`.
4. Do not generate or run vehicle simulation; final Keil build and board validation remain manual project-boundary checks.

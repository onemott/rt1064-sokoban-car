# Three-Level DUCT Motion Profiles Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Give each of the three competition levels an independently tunable DUCT motion profile grid without changing the current profile values or the `main` worktree.

**Architecture:** Keep the existing mutable `g_profile_grid[3][2]` as the only motion/PWA-facing active grid. Add three complete DUCT initializer templates and copy the appropriate template into the active grid only at safe level boundaries: level 1 at startup/new-match reset, level 2 after level 1 completes, and level 3 after level 2 completes. Same-level verification retries do not advance the counter and therefore do not reload the profile.

**Tech Stack:** C/C++17-style embedded firmware, RT-Thread, ARMCLANG V6.24, Keil MDK worktree build.

---

### Task 1: Define Three Independent DUCT Profile Templates

**Files:**
- Modify: `Project/CODE/motion_parameter_defaults.h`
- Modify: `Project/CODE/motion_model.h`

**Step 1: Add the level-count contract**

Define a three-level motion-profile count and declare one API that applies a 1-based game level to the active profile grid.

**Step 2: Split the current DUCT initializer**

Create complete level-1, level-2, and level-3 DUCT grid initializer macros. Copy the current DUCT values byte-for-byte into all three so this structural change introduces no parameter adjustment. Retain the legacy DUCT initializer name as the level-1 compatibility alias.

**Step 3: Review parameter invariants**

Verify that all 18 cells across the three templates contain the same `v_max`, `a_acc`, `a_dec`, `min_profile_distance`, `j_acc`, and `j_dec` expressions as the current single DUCT grid.

### Task 2: Add the Active-Grid Loader

**Files:**
- Modify: `Project/CODE/motion_model.c`

**Step 1: Add immutable DUCT templates**

Instantiate a three-level constant template table only for the DUCT compile-time parameter variant. Leave the NORMAL variant with its existing single grid and behavior.

**Step 2: Implement the loader**

Implement the 1-based level API. Reject out-of-range inputs, copy one complete template into `g_profile_grid` under the existing short interrupt critical-section convention, and compile it as a no-op for NORMAL so NORMAL runtime/PWA behavior is unchanged.

**Step 3: Inspect the active-grid consumers**

Confirm that motion selection and PWA continue to read/write the unchanged `g_profile_grid[segment][axis]` symbol.

### Task 3: Wire Real Level Transitions

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/serial_uart.c`

**Step 1: Guard the shared three-level contract**

Add a compile-time check that `GAME_LEVEL_COUNT` matches the motion profile level count.

**Step 2: Advance only after a completed level**

Immediately after the existing `g_auto_run_count++`, apply `g_auto_run_count + 1` only while another real level remains. This gives transitions `0 -> 1 => level 2` and `1 -> 2 => level 3`; the final `2 -> 3` completion retains level 3 for terminal/check runs.

**Step 3: Reset a new match to level 1**

In `start_zone_handoff_reset_for_new_round()`, restore the level-1 template after resetting `g_auto_run_count` to zero. Do not touch same-level verification/retry paths because they intentionally do not increment the counter.

### Task 4: Document, Verify, and Commit

**Files:**
- Modify: `CHANGELOG.md`

**Step 1: Document the runtime mapping**

Top-insert a changelog entry describing the three templates, transition timing, unchanged initial numbers, NORMAL behavior, and board acceptance boundary.

**Step 2: Run source checks**

Run `git diff --check`, inspect all call sites, verify the original `main` worktree status is unchanged, and explicitly complete the four project commit checks.

**Step 3: Run the firmware build**

Run a full Keil rebuild of `Project/MDK/RT106X.uvprojx` in the isolated worktree. Require `0 Error(s), 0 Warning(s)` and record `Program Size`; no host vehicle simulation is permitted.

**Step 4: Commit on the feature branch**

Commit the scoped source, changelog, and plan files on `feat/level-motion-profile`. Do not merge or push, and leave the original `main` worktree untouched.

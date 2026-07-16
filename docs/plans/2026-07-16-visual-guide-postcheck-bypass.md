# Visual Guide Post-check Bypass Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add a default-enabled bypass that starts the next high-level visual-guided move immediately after the odometry segment reaches its target.

**Architecture:** Define one validated project-level compile-time switch. Compile a state-cleaning early return immediately after successful physical motion when post-check is disabled; leave the existing post-check block untouched when enabled.

**Tech Stack:** C/C++, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell.

---

### Task 1: Add the project-level switch

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`

**Step 1:** Add `VIS_GUIDE_POSTCHECK_ENABLED` with default `0`, a duplicate-definition guard, and a `0/1` validation error.

**Step 2:** Inspect all symbol definitions and consumers with `rg` and confirm there is exactly one definition.

### Task 2: Add the successful-segment bypass

**Files:**
- Modify: `Project/CODE/motion_model.c`

**Step 1:** Immediately after the physical segment loop succeeds, add a `#if !VIS_GUIDE_POSTCHECK_ENABLED` branch.

**Step 2:** In the branch, clear visual-guide streak/action/debug state under the existing interrupt lock, set `s_last_move_result`, emit one gated `LOG_I`, and return `MOVE_RESULT_REACHED`.

**Step 3:** Keep the existing `post_ref_seq` and `visual_guide_run_post_check()` block byte-for-byte unchanged under the enabled build.

### Task 3: Verify both compile-time states

**Files:**
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run whitespace, diff, macro uniqueness, and source-structure checks.

**Step 2:** Preprocess or otherwise prove that `0` selects the early return and `1` selects the existing post-check path.

**Step 3:** Build the default `0` state with Keil ARMCLANG V6.24 and require `0 Error(s), 0 Warning(s)`.

**Step 4:** Temporarily set the macro to `1`, build again with the same requirement, then restore the committed default `0` using `apply_patch`.

### Task 4: Commit

**Files:**
- Add: `docs/plans/2026-07-16-visual-guide-postcheck-bypass-design.md`
- Add: `docs/plans/2026-07-16-visual-guide-postcheck-bypass.md`
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/motion_model.c`

**Step 1:** Re-run the four-item feature checklist and record why each item is satisfied.

**Step 2:** Confirm the isolated worktree contains no unrelated changes.

**Step 3:** Commit with a conventional `feat(motion):` message and report the branch, commit, build evidence, and required board-side COM8 verification.

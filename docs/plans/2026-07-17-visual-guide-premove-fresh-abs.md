# Visual Guide Pre-move Fresh ABS Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Prefer one newly sequenced ABS frame before each physical visual-guided move, then continue with the current usable ABS after a 1500ms wait timeout when post-check is disabled.

**Architecture:** Capture a local ABS sequence at each visual action entry and wait up to 1500ms for a greater valid/fresh sequence under the post-check-disabled compile branch. Preserve and consume the accepted new snapshot in the unchanged target calculation; on wait timeout, fall back to the original current-snapshot and odometry path.

**Tech Stack:** C/C++, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell.

---

### Task 1: Add the gated pre-move sequence wait

**Files:**
- Modify: `Project/CODE/motion_model.c`

**Step 1:** Under `#if !VIS_GUIDE_POSTCHECK_ENABLED`, add function-local baseline sequence, wait-start tick, and captured flag.

**Step 2:** Capture the first readable snapshot as the sequence baseline and continue without moving; require the later greater sequence to pass valid/parse/fresh checks.

**Step 3:** Poll at `MOVE_OUTER_LOOP_DT_MS`; when a qualified new snapshot arrives, retain it for the unchanged target calculation and `pose_observer_reset()` path.

**Step 4:** Bound the wait with `VIS_GUIDE_POSTCHECK_HARD_TIMEOUT_MS`; on timeout continue through the original current ABS validation, visual anchoring, and odometry path.

### Task 2: Synchronize documentation

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `CHANGELOG.md`
- Add: `docs/plans/2026-07-17-visual-guide-premove-fresh-abs-design.md`
- Add: `docs/plans/2026-07-17-visual-guide-premove-fresh-abs.md`

**Step 1:** Update the macro comment so `0` clearly means no post-check plus a bounded pre-move new-frame preference with current-ABS fallback.

**Step 2:** Top-insert the behavior, preserved paths, timeout semantics, and build evidence in `CHANGELOG.md`.

### Task 3: Verify both compile-time states

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run diff, whitespace, macro-boundary, and target-path checks.

**Step 2:** Build the current checked-in macro `1` and require ARMCLANG `0 Error(s), 0 Warning(s)`.

**Step 3:** Temporarily switch to macro `0`, rebuild with the same requirement, restore the user's checked-in `1`, and rebuild the final artifact.

### Task 4: Commit

**Step 1:** Complete the four-item feature checklist, including proof that no cross-action global state was added.

**Step 2:** Confirm both the main and isolated worktrees retain their intended state.

**Step 3:** Commit the isolated branch with a conventional `feat(motion):` message; do not merge or push unless separately requested.

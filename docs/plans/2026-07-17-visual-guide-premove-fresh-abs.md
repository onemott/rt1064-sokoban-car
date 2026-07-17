# Visual Guide Pre-move Fresh ABS Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Provide compile-time selectable bounded or unlimited waiting for a newly sequenced ABS frame before each physical visual-guided move when post-check is disabled.

**Architecture:** Keep one local sequence-wait loop under the post-check-disabled branch and use `VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED` only to compile in or remove its 1500ms timeout branch. Preserve and consume an accepted new snapshot in the unchanged target calculation; bounded timeout falls back to the current snapshot, while unlimited mode remains in the loop.

**Tech Stack:** C/C++, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell.

---

### Task 1: Add the wait-strategy compile switch

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`

**Step 1:** Add `VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED` with Chinese comments describing both values and its dependency on `VIS_GUIDE_POSTCHECK_ENABLED=0`.

**Step 2:** Default the macro to `0` to preserve bounded waiting and reject values other than `0` or `1` at preprocessing time.

### Task 2: Select the timeout branch at compile time

**Files:**
- Modify: `Project/CODE/motion_model.c`

**Step 1:** Keep the shared local baseline, polling, valid/parse/fresh checks, and accepted-snapshot handoff unchanged.

**Step 2:** Compile the existing 1500ms timeout-and-continue block only when the new macro is `0`; compile no deadline branch when it is `1`.

**Step 3:** Confirm the entire wait implementation remains under `#if !VIS_GUIDE_POSTCHECK_ENABLED`.

### Task 3: Synchronize documentation

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/motion_model.h`
- Modify: `CHANGELOG.md`
- Modify: `docs/plans/2026-07-17-visual-guide-premove-fresh-abs-design.md`
- Modify: `docs/plans/2026-07-17-visual-guide-premove-fresh-abs.md`

**Step 1:** Update the macro comments and design so both modes and their defaults are explicit.

**Step 2:** Top-insert the behavior, preserved paths, timeout semantics, and build evidence in `CHANGELOG.md`.

### Task 4: Verify the compile-time matrix

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run diff, whitespace, macro-boundary, and target-path checks.

**Step 2:** Build `VIS_GUIDE_POSTCHECK_ENABLED=0` with wait-forever `0` and require ARMCLANG `0 Error(s), 0 Warning(s)`.

**Step 3:** Build `VIS_GUIDE_POSTCHECK_ENABLED=0` with wait-forever `1` and require the same result.

**Step 4:** Restore `VIS_GUIDE_POSTCHECK_ENABLED=1` and wait-forever `0`, rebuild, and require the pre-change program size and AXF SHA-256 to remain identical.

### Task 5: Commit

**Step 1:** Complete the four-item feature checklist, including proof that no cross-action global state was added.

**Step 2:** Confirm both the main and isolated worktrees retain their intended state.

**Step 3:** Commit the isolated branch with a conventional `feat(motion):` message; do not merge or push unless separately requested.

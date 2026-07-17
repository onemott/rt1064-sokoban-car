# Visual Guide ABS Settle Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Gate postcheck-disabled visual moves on 400ms of stable newly sequenced ABS coordinates, then anchor from the final stable frame.

**Architecture:** Replace the current one-new-frame pre-move wait with a local ABS stability state machine under `#if !VIS_GUIDE_POSTCHECK_ENABLED`. Poll every 10ms, process only greater valid/fresh sequences, reset the 400ms window on a per-axis delta above 0.10 grid, and preserve the existing bounded-versus-forever compile switch.

**Tech Stack:** C/C++, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell.

---

### Task 1: Define visual settle policy macros

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/project_compile_switches.h`

**Step 1:** Add `VIS_GUIDE_PREMOVE_ABS_SETTLE_POLL_MS=10u`, `VIS_GUIDE_PREMOVE_ABS_SETTLE_DELTA_MAX_GRID=0.10f`, and `VIS_GUIDE_PREMOVE_ABS_SETTLE_STABLE_MS=400u` with Chinese comments.

**Step 2:** Carry the user's current `VIS_GUIDE_POSTCHECK_ENABLED=0` selection into the isolated worktree and keep the bounded/forever switch default unchanged.

### Task 2: Replace the one-frame gate with ABS stability detection

**Files:**
- Modify: `Project/CODE/motion_model.c`

**Step 1:** Keep all settle state function-local and inside `#if !VIS_GUIDE_POSTCHECK_ENABLED`.

**Step 2:** Poll every 10ms and ignore repeated, invalid, parse-failed, or stale snapshots.

**Step 3:** Establish the first accepted snapshot as the baseline; reset the stable start on a row or column delta above 0.10 grid.

**Step 4:** After 400ms of stable new-sequence samples, preserve the final snapshot for the unchanged target calculation and PoseObserver reset.

**Step 5:** In bounded mode, retain the 1500ms current-ABS fallback; in forever mode, compile out that deadline.

### Task 3: Verify compile-time isolation

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1:** Rebuild `POSTCHECK=0`, wait-forever `0` and require `0 Error(s), 0 Warning(s)`.

**Step 2:** Rebuild `POSTCHECK=0`, wait-forever `1` and require the same result.

**Step 3:** Rebuild `POSTCHECK=1`, wait-forever `0`; compare program size and AXF SHA-256 with the accepted macro-1 baseline.

**Step 4:** Restore final `POSTCHECK=0`, wait-forever `0` and rebuild the final artifact.

### Task 4: Document and commit

**Files:**
- Modify: `CHANGELOG.md`

**Step 1:** Record the settle semantics, user-provided values, preserved postcheck-1 path, and build matrix.

**Step 2:** Complete the four-item feature checklist and prove no cross-action global state was added.

**Step 3:** Commit the isolated branch with `❗EXCEPTION❗` and `含用户手动改动` attribution.

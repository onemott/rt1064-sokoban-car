# Centralized Motion Parameter Defaults Implementation Plan

> **Target update:** 本计划的参数集中化实现仍有效；双 target 构建步骤已由
> `2026-07-16-single-target-motion-variant.md` 取代，当前在同一个原 v6 target 下手动切宏验证。
> 历史 v5 target 后续也已删除，Keil 工程最终只保留原 v6。

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Move every NORMAL/DUCT motion and wheel-speed default into one compile-time configuration header without changing existing runtime behavior.

**Architecture:** A type-independent macro-only header owns both complete default sets and all active aliases. Existing C modules keep the same mutable live globals and initialize them directly from the selected macros, so PWA behavior and the control hot path remain unchanged.

**Tech Stack:** C/C++, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell, Git worktree.

---

### Task 1: Freeze the live parameter matrix

**Files:**
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/speed_control.c`

**Steps:**

1. Record every NORMAL and DUCT profile, position, angle, ramp, BODY, bias and speed value.
2. Carry the user's current `NORMAL_POS_KP=-0.31f`; keep `DUCT_POS_KP=-0.30f`.
3. Record direction order `FWD/BACK/LEFT/RIGHT` and wheel order `LF/RF/LB/RB`.
4. Confirm the isolated worktree is clean at `aa819f3` before editing.

### Task 2: Create the single parameter header

**Files:**
- Create: `Project/CODE/motion_parameter_defaults.h`

**Steps:**

1. Add include guards and require the selector definitions from `project_compile_switches.h`.
2. Add contiguous NORMAL and DUCT sections containing all variant-specific numbers.
3. Express profile and speed tables as type-independent initializer macros.
4. Add one active-alias block selected by `MOTION_PARAMETER_VARIANT`.
5. Do not define storage, types, structure switches or shared policy parameters in this header.

### Task 3: Route Motion initialization through the header

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`

**Steps:**

1. Include the new defaults header from `motion_model.h`.
2. Replace old numeric NORMAL macros with compatibility aliases to the centralized defaults.
3. Remove DUCT defaults and active aliases from `motion_model.c`.
4. Initialize angle, position, ramp and profile live globals from centralized active macros.
5. Keep all consumers, live symbols, feature gates and control flow unchanged.

### Task 4: Route Speed initialization through the header

**Files:**
- Modify: `Project/CODE/speed_control.c`

**Steps:**

1. Replace the duplicated `#if` tables with one set of mutable live globals.
2. Initialize PID, bias, FF/CC, static FF and HOLD fields from active initializer/scalar macros.
3. Preserve PWA writers, `speed_pid_apply_direction()`, direction order and wheel order.
4. Confirm inactive defaults do not create a second runtime bank.

### Task 5: Keep the entry in the sole Keil target group

**Files:**
- Modify: `Project/MDK/RT106X.uvprojx`

**Steps:**

1. Add `motion_parameter_defaults.h` beside `motion_model.h` in the original v6 target file group.
2. Keep target defines, output directories, optimization and source membership otherwise unchanged.
3. Parse the XML and verify the new header occurs exactly once in the sole retained target.

### Task 6: Static parity and project checks

**Files:**
- Verify all modified source and plan files.

**Steps:**

1. Compare the complete before/after NORMAL and DUCT numeric matrices.
2. Scan for variant values or active aliases outside `motion_parameter_defaults.h`.
3. Run `git -c core.whitespace=cr-at-eol diff --check`.
4. Check that the main worktree's six user-modified files and contents are untouched.
5. Complete the four-item project commit checklist.

### Task 7: Build both variants

**Files:**
- Build: `Project/MDK/RT106X.uvprojx`

**Steps:**

1. Select NORMAL in `project_compile_switches.h`, build `nor_sdram_zf_dtcm_v6` and require
   `0 Error(s), 0 Warning(s)`.
2. Restore DUCT in the same header, rebuild the same target and require
   `0 Error(s), 0 Warning(s)`.
3. Restore any temporary project/build selection state and recheck the source diff.
4. Do not flash hardware or run vehicle scripts/simulation.

### Task 8: Review and commit

**Files:**
- Stage: the two plan files, the new defaults header, the three owning source/header files and
  `Project/MDK/RT106X.uvprojx`.
- Modify: `CHANGELOG.md`
- Modify: `AGENTS.md`
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt`

**Steps:**

1. Re-read all live parameter values immediately before commit.
2. Independently review macro expansion, initializer shape and PWA mutability.
3. Record the centralized entry, preserved values and single-target two-variant build evidence in `CHANGELOG.md`.
4. Commit as one structural refactor after `aa819f3`, noting the carried user NORMAL `POS_KP` value.
5. Do not merge to dirty `main` and do not push unless separately requested.

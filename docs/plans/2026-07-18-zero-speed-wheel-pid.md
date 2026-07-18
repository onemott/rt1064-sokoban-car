# Zero-Speed Wheel PID Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add a compile-time-gated common wheel-speed PID bank used only while all four raw wheel targets are exactly zero.

**Architecture:** Select between the common zero-speed bank and the existing direction-specific bank immediately before the 5ms wheel PID calculations. Gain switching is bumpless because dynamic PID state is preserved, and the disabled preprocessor path retains the existing direction selector unchanged.

**Tech Stack:** C, RT-Thread, ARMCLANG V6.24, Keil MDK, Git worktree.

---

### Task 1: Establish the disabled-state baseline

**Files:**
- Inspect: `Project/MDK/RT106X.uvprojx`
- Inspect: `Project/MDK/Objects/RT106X.build_log.htm`

**Step 1:** Build target `nor_sdram_zf_dtcm_v6` before adding the feature.

**Step 2:** Record AXF size and SHA-256 for the disabled-state reference.

### Task 2: Add the compile-time configuration

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/motion_parameter_defaults.h`

**Step 1:** Add `WHEEL_ZERO_SPEED_PID_ENABLED` as the structural gate.

**Step 2:** Add NORMAL and DUCT common zero-speed parameter initializers under the gate, using the user-provided values.

**Step 3:** Add the active-variant alias only while the feature is enabled.

### Task 3: Add bumpless zero-speed selection

**Files:**
- Modify: `Project/CODE/speed_control.c`

**Step 1:** Add gated zero-speed parameters, active state, and exact four-target predicate.

**Step 2:** Preserve the existing direction selector byte-for-byte in the macro-off branch.

**Step 3:** In the macro-on branch, switch all wheels to the common bank only when all raw targets are zero; otherwise restore the latest direction bank before PID calculation.

**Step 4:** Clear the zero-speed activity marker whenever ordinary PID parameters are explicitly reloaded.

**Step 5:** Reject simultaneous zero-speed PID and AUTOZERO policies at compile time.

### Task 4: Document and verify

**Files:**
- Modify: `CHANGELOG.md`

**Step 1:** Add a top milestone describing the trigger, parameter values, state preservation, mutual exclusion, and compile boundary.

**Step 2:** Run `git diff --check` and inspect the complete diff.

**Step 3:** Build with the feature disabled and compare AXF size/SHA-256 with Task 1.

**Step 4:** Build with the feature enabled and require `0 Error(s), 0 Warning(s)`.

**Step 5:** Restore the intended enabled configuration, commit all requested files plus preserved user edits, and mark the parameter exception in the commit subject.

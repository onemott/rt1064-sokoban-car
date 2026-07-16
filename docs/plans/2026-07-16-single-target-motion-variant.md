# Single Target Motion Variant Selection Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Remove the duplicated DUCT Keil target and make the header macro the only manual NORMAL/DUCT selector for the original v6 target.

**Architecture:** Both parameter sets remain compile-time defaults in the centralized parameter header. `project_compile_switches.h` directly selects one set, while the single original v6 target owns the unchanged output and debug configuration.

**Tech Stack:** C/C++, ARMCLANG V6.24, Keil MDK XML, PowerShell, Git worktree.

---

### Task 1: Freeze target and selector state

**Files:**
- Verify: `Project/MDK/RT106X.uvprojx`
- Verify: `Project/MDK/RT106X.uvoptx`
- Verify: `Project/CODE/project_compile_switches.h`

**Steps:**

1. Record target names, output paths, compiler defines and current-target flags.
2. Prove the DUCT target has no unique source files or build settings beyond variant metadata.
3. Confirm the isolated branch is clean at `c52a72a`.

### Task 2: Make the header the only selector

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`

**Steps:**

1. Replace the stale dual-target comment with the single-target manual workflow.
2. Remove the `#ifndef` compiler-override path.
3. Keep a direct default DUCT definition and the existing NORMAL/DUCT validation.
4. Do not modify any tuning value in `motion_parameter_defaults.h`.

### Task 3: Remove the duplicated Keil target

**Files:**
- Modify: `Project/MDK/RT106X.uvprojx`
- Modify: `Project/MDK/RT106X.uvoptx`

**Steps:**

1. Use an XML parser with whitespace preservation to remove only the `_duct` target nodes.
2. Verify the original v6 remains current and retains its output/debug settings.
3. Keep historical DUCT output directories and ignore rules untouched; they are not active targets.
4. Parse both XML files and scan for DUCT target/output/define remnants.

### Task 4: Update current architecture documentation

**Files:**
- Modify: `AGENTS.md`
- Modify: `CHANGELOG.md`
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt`
- Modify: `docs/plans/2026-07-14-duct-compile-time-motion-variants-design.md`
- Modify: `docs/plans/2026-07-14-duct-compile-time-motion-variants.md`
- Modify: `docs/plans/2026-07-16-motion-parameter-defaults-design.md`
- Modify: `docs/plans/2026-07-16-motion-parameter-defaults.md`

**Steps:**

1. Mark the copied-target design as superseded without rewriting historical evidence.
2. Document the single v6 target, direct header selector and shared output path.
3. Update PWA persistence instructions to say edit the macro, rebuild and reflash the same target.

### Task 5: Build both variants through one target

**Files:**
- Temporarily modify and restore: `Project/CODE/project_compile_switches.h`
- Build: `Project/MDK/RT106X.uvprojx`

**Steps:**

1. Select NORMAL in the header and rebuild `nor_sdram_zf_dtcm_v6`.
2. Require `0 Error(s), 0 Warning(s)` and record output/hash.
3. Restore default DUCT and rebuild the same target.
4. Require `0 Error(s), 0 Warning(s)` and verify final source selects DUCT.

### Task 6: Review and commit

**Files:**
- Stage: all implementation and current-architecture documentation files above.

**Steps:**

1. Run XML invariants, target-reference scans and CRLF-aware `diff --check`.
2. Verify `motion_parameter_defaults.h` and all tuning values are byte-identical to `c52a72a`.
3. Verify the main worktree's user-owned dirty files remain untouched.
4. Complete the project four-item checklist and commit without merging or pushing.

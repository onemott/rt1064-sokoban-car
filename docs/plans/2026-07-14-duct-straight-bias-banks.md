# Duct Straight Bias Banks Implementation Plan

> Historical plan. Its runtime armed-state bank selection was superseded by
> `2026-07-14-duct-compile-time-motion-variants.md`; current firmware selects one BIAS set at compile time.

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add independent normal and duct-fan four-direction straight-bias parameters while preserving the exact selection used by each control tick through odometry inversion.

**Architecture:** Cache two four-direction tangent banks at startup. Extend the existing atomic selection with one bank bit, choose the bank once from `duct_fan_is_armed()` in the pure control helper, and make odometry decode the bank from its one-frame selection snapshot rather than rereading fan state.

**Tech Stack:** C, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell, Git worktrees.

---

### Task 1: Capture the macro-off baseline

**Files:**
- Temporarily modify: `Project/CODE/motion_model.h`
- Build: `Project/MDK/RT106X.uvprojx`

**Steps:**
1. Record the current user values and clean feature-worktree status.
2. Temporarily set `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=0` and `OMNI_DIRECTION_EXPERIMENT_ENABLED=0` only.
3. Full rebuild `nor_sdram_zf_dtcm_v6`; archive log, AXF, `motion_model.o`, map and hashes outside the repository.
4. Restore both user gate values and verify no source diff remains.

### Task 2: Add the independent parameter banks

**Files:**
- Modify: `Project/CODE/motion_model.h:79-115`
- Modify: `Project/CODE/motion_model.c:1867-2055`

**Steps:**
1. Add four `DUCT_BODY_STRAIGHT_*_BIAS_DEG` macros with behavior-preserving copies of the current normal values.
2. Split direction mask from selection valid mask and reserve bit `SPEED_PID_DIR_COUNT` for the DUCT bank.
3. Change the tangent cache to normal/duct banks; compile the duct bank only when `DUCT_FAN_ENABLED=1`.
4. Initialize all compiled banks before PIT starts; preserve identity initialization order.
5. Generate direction bits first. Only for non-identity translation, read `duct_fan_is_armed()` once and attach the bank bit.
6. Decode both direction and bank in `motion_body_straight_bias_tangents()`; reject duct-only identity and invalid selections.
7. Keep the control shear and inverse equations unchanged.

### Task 3: Keep diagnostics truthful

**Files:**
- Modify: `Project/USER/src/main.c:109-260`

**Steps:**
1. Snapshot the armed state once when the KEY5 experiment starts.
2. Select the logged BIAS from the same normal/duct parameter bank for all four direction cases.
3. Add `bias_bank=NORMAL/DUCT` to the unified start log without changing the four-way control structure or cleanup.

### Task 4: Verify safety and build combinations

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/USER/src/main.c`

**Steps:**
1. Run `git diff --check` and scans for bank-bit uniqueness, identity semantics and unchanged shear equations.
2. Prove the new BIAS chain reads `duct_fan_is_armed()` only while building the control selection;
   inverse/odometry read only selection. Keep the two existing BODY correction reads unchanged.
3. Full rebuild the final default configuration.
4. Temporarily set `DUCT_FAN_ENABLED=0`, rebuild, and restore.
5. Temporarily set both bias/experiment gates off, rebuild, compare with Task 1, and restore.
6. Temporarily enable PWA and disable its mutually exclusive alarm-only page, rebuild, and restore.
7. Re-read current user parameters and verify no profile, FF, distance, BODY or ordinary BIAS value changed.

### Task 5: Document, commit and integrate

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `docs/实验日志/20260714/body-straight-shear/README.md`

**Steps:**
1. Document the two banks, bank-bit timing, build evidence and runtime overhead.
2. Complete the four-item project checklist.
3. Commit implementation with `❗EXCEPTION❗`, explicitly noting that new duct values are initial behavior-preserving copies and existing user tuning is unchanged.
4. Fast-forward `main`, rebuild the main worktree and do not push unless explicitly requested.

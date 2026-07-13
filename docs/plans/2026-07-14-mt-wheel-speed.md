# Four-Wheel M/T Speed Measurement Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add a hardware-synchronized M/T speed measurement interface for the four active-wheel encoders while preserving the current 5 ms M-method PID feedback and all motion parameters.

**Architecture:** Keep each encoder's existing QTIMER count channel and convert it from read-then-clear operation to continuous 16-bit counting with modulo deltas. Use the otherwise idle paired QTIMER channel as an IPG/128 free-running clock whose capture register is latched by the encoder edge; combine synchronized pulse displacement and captured elapsed ticks into an M/T estimate. Count-and-direction mode captures PULSE rising edges, while quadrature mode captures B-phase edges in both the time channel and the encoder count channel so pulse position and time share the same boundary.

**Tech Stack:** NXP i.MX RT1064 QTIMER, ARMCLANG/Keil MDK, RT-Thread FinSH, C11-compatible embedded C.

---

### Task 1: Document the hardware and behavioral contract

**Files:**
- Create: `docs/plans/2026-07-14-mt-wheel-speed.md`

**Step 1:** Record the four logical-wheel to QTIMER count/time-channel mapping.

**Step 2:** Record that PID, odometry, kinematics, direction compensation, wheel geometry, gear teeth, and calibration values remain unchanged.

**Step 3:** Define M/T validity: two synchronized captures are required; a direction reversal starts a new baseline; no new edge eventually marks the estimate stale and returns zero.

### Task 2: Add the M/T measurement module

**Files:**
- Create: `Project/CODE/wheel_speed_mt.h`
- Create: `Project/CODE/wheel_speed_mt.c`

**Step 1:** Define logical wheel IDs and a snapshot containing signed pulse displacement, elapsed/age ticks, equivalent pulse/5ms, wheel rad/s, wheel m/s, validity, stale state, and measurement state.

**Step 2:** Configure TMR2 channels 1/3 and TMR1 channels 1/3 as IPG/128 free-running capture timers without changing encoder pin mux or the active count channels.

**Step 3:** Implement continuous 16-bit encoder modulo differencing. Preserve the existing LF/RF/LB/RB sign convention exactly and return the same M-method pulse/5ms values to `speed_control.c`.

**Step 4:** Implement synchronized M/T updates. Reuse `ENCODER_LINES`, `ENCODER_GEAR_TEETH`, `DRIVEN_GEAR_TEETH`, `WHEEL_RADIUS`, `PID_dT`, and `pulse_to_regular()` from the current motion model instead of copying parameter values.

**Step 5:** Add interrupt-safe snapshot access and a read-only `wheel_speed_mt_status` FinSH command for board comparison.

### Task 3: Integrate without changing control consumers

**Files:**
- Modify: `Project/CODE/My_all_headfile.h`
- Modify: `Project/CODE/speed_control.c`

**Step 1:** Initialize the M/T hardware after the four encoder counters are initialized.

**Step 2:** Reset the software/capture baseline immediately before PIT_CH0 starts.

**Step 3:** Replace four `encoder_get_count()` plus `encoder_clear_count()` operations with one measurement call returning four equivalent M-method deltas.

**Step 4:** Leave PID feedback globals, position accumulation, `update_position()`, and all downstream consumers on the returned 5 ms M-method deltas.

### Task 4: Add both Keil target entries and release documentation

**Files:**
- Modify: `Project/MDK/RT106X.uvprojx`
- Modify: `CHANGELOG.md`

**Step 1:** Add `wheel_speed_mt.c/.h` to the CODE group in both V5 and V6 targets.

**Step 2:** Add a top changelog entry explaining the new interface, current non-use by PID, parameter reuse, and required board regression.

### Task 5: Verify source safety and target build

**Files:**
- Inspect: `Project/CODE/speed_control.c`
- Inspect: `Project/CODE/motion_model.c`
- Inspect: `Project/USER/src/isr.c`
- Inspect: `Project/MDK/RT106X.uvprojx`

**Step 1:** Use `rg` to prove that the speed ISR no longer clears the four active encoder counters and that all M/T symbols have valid definitions and consumers.

**Step 2:** Compare the four sign assignments, `update_position()` arguments, mecanum helpers, four direction-correction values, PID/profile/MAX values, and compile-time decision blocks against the starting commit.

**Step 3:** Parse the Keil project as XML and confirm the new source appears once in each target.

**Step 4:** Run `git diff --check`.

**Step 5:** Run a full Keil V6 `nor_sdram_zf_dtcm_v6` Rebuild and require `0 Error(s), 0 Warning(s)`; record Code/RO/RW/ZI and the AXF SHA-256.

### Task 6: Review and commit

**Files:**
- Review: all changed files

**Step 1:** Review the complete diff for unrelated changes and race/overflow behavior.

**Step 2:** Explicitly check the four project commit items: decision values, helper/direction calls, global/reset integrity, and four-direction plus fallback structural symmetry.

**Step 3:** Stage only task files and commit with a temporary UTF-8 message file via `git commit -F`.

# Speed Static Friction Feedforward Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use executing-plans to implement this plan task-by-task.

**Goal:** Add a per-direction, per-wheel static-friction PWM feedforward interface so lateral starts can be synchronized without changing the requested wheel speeds.

**Architecture:** Keep kinematics and the incremental speed PID unchanged. Compose a separate applied PWM from the PID state, the existing acceleration feedforward, and a signed static-friction term after `PID_Calculate_Incremental()`, then clamp and send that applied value to the motor driver. All new compensation parameters default to zero.

**Tech Stack:** C, RT-Thread, ARMCLANG/Keil MDK, existing 5 ms speed-control ISR.

---

### Task 1: Add the static-friction parameter interface

**Files:**
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/CODE/speed_control.h`

**Steps:**
1. Add a structural enable switch and a `[direction][wheel]` PWM table using the existing `SPEED_PID_DIR_*` and LF/RF/LB/RB ordering.
2. Initialize all 16 entries to `0.0f`; LEFT/RIGHT are the intended first tuning rows.
3. Export the table declaration from `speed_control.h`.
4. Add a helper that returns `sign(ref_target) * table[direction][wheel]`, returning zero for disabled, tuning, invalid, or zero-target cases.

### Task 2: Compose and apply the real motor PWM

**Files:**
- Modify: `Project/CODE/speed_control.c`

**Steps:**
1. Preserve `PID_Incremental_t::Out` as PID-owned state.
2. Calculate acceleration feedforward as a local output term rather than accumulating it into `Out`.
3. Classify acceleration versus braking by target-magnitude change so positive and negative wheel targets are symmetric.
4. Add the static-friction term, clamp the composed result to `MaxOut`, store it in a four-wheel applied-PWM array, and send that array to `motor_0_pwm()` through `motor_3_pwm()`.
5. Verify zero static compensation plus disabled acceleration feedforward produces the same motor command as the current code.

### Task 3: Make compensation observable and document tuning

**Files:**
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/CODE/speed_control.h`
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt`
- Modify: `CHANGELOG.md`

**Steps:**
1. Update the speed-loop debug page so `pwm` is the actual applied PWM rather than a cast of PID `Out`.
2. Export a read-only applied-PWM getter for future PWA or shell diagnostics.
3. Document the parameter table location, sign semantics, LEFT/RIGHT row workflow, and rollback method.
4. Document board tuning: first capture uncompensated LEFT/RIGHT all-wheel starts, then raise only the late wheel's entry in small user-controlled steps, checking start skew, stop creep, reversal, and steady lateral drift.

### Task 4: Verify and commit

**Files:**
- Verify all modified files.

**Steps:**
1. Run `git diff --check` and targeted `rg` checks for the full data flow.
2. Run a clean Keil rebuild of `Project/MDK/RT106X.uvprojx` and confirm zero errors and zero warnings.
3. Complete the project's four-item decision/helper/global/flow checklist.
4. Commit the design document separately, then commit the implementation and documentation atomically.


# Four-Direction Timed Omnidirectional Experiment Implementation Plan

> **Superseded (2026-07-14):** The timed open-loop design does not represent the
> formal task motion chain. See
> `docs/plans/2026-07-14-four-direction-formal-motion-bias.md`.

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add a compile-time-gated KEY5 experiment that performs one of four timed body-frame omnidirectional moves while HOLD keeps the starting heading.

**Architecture:** Reuse the current `g_depart_direction` selection latch and `move_omnidirectional()` motion API. Compile the experiment runner and KEY5 override only when the new macro is enabled, while preserving the existing POSITION_LOOP/formal departure block verbatim under the disabled branch.

**Tech Stack:** C, RT-Thread semaphores/timing, ARMCLANG/Keil MDK, PowerShell static checks.

---

### Task 1: Add the compile-time configuration surface

**Files:**
- Modify: `Project/CODE/motion_model.h:79-102`

**Step 1: Add the feature switch and four parameter groups**

Define `OMNI_DIRECTION_EXPERIMENT_ENABLED` plus BACK/FWD/LEFT/RIGHT `SPEED`,
`DURATION_MS`, and `BIAS_DEG` macros. Document units, angle convention, key mapping,
and the requirement that PID exclusive tuning mode be disabled for KEY5 dispatch.

**Step 2: Add a compile-time conflict guard**

Emit `#error` when both the new experiment and `POSITION_LOOP_EXPERIMENT_ENABLED`
are enabled, because both own KEY5.

**Step 3: Verify the configuration text**

Run: `rg -n "OMNI_DIRECTION_EXPERIMENT|POSITION_LOOP_EXPERIMENT" Project/CODE/motion_model.h`

Expected: one disabled total switch, twelve direction parameters, and one conflict guard.

### Task 2: Implement the four-direction runner

**Files:**
- Modify: `Project/USER/src/main.c:103`

**Step 1: Add a macro-gated runner**

Under `#if OMNI_DIRECTION_EXPERIMENT_ENABLED`, snapshot and clear
`g_depart_direction`, map zero to SWITCH3 HIGH=LEFT / LOW=RIGHT, and select a
direction configuration with a symmetric four-case switch.

**Step 2: Lock heading independently of translation bias**

In an interrupt-protected block, assign `AngleSetpoint=current_angle`, enable angle
integration, select HOLD, and enable `SysAnglePID_flag`. Pass only
`base_angle+bias` to `move_omnidirectional()` with `omega=0`.

**Step 3: Stop through the same API**

After the duration expires, call `move_omnidirectional(0, 0, 0, 0)` and emit one
common completion log. Do not add global state.

**Step 4: Route KEY5 through an outer compile-time branch**

Place the new runner in an outer `#if/#else` around the existing KEY5 block so the
current POSITION_LOOP/formal departure block remains byte-for-byte unchanged.

### Task 3: Verify off-state and both build states

**Files:**
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/USER/src/main.c`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1: Run structural checks**

Run: `git diff --check`

Expected: no whitespace errors.

Extract the nested KEY5 block and compare it with `HEAD:Project/USER/src/main.c`.

Expected: exact match, proving the disabled experiment retains the old dispatch.

**Step 2: Build with the total switch disabled**

Run: `D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -o <off-log>`

Expected: build summary reports 0 errors.

**Step 3: Build with the total switch enabled**

Temporarily change only `OMNI_DIRECTION_EXPERIMENT_ENABLED` from 0 to 1, rebuild
to a separate log, then restore it to 0.

Expected: build summary reports 0 errors and final diff keeps the default switch off.

### Task 4: Document and commit

**Files:**
- Modify: `CHANGELOG.md`

**Step 1: Add a top changelog entry**

Record the four direction mapping, per-direction macros, heading-lock behavior, and
zero-overhead disabled state.

**Step 2: Complete the four-item commit checklist**

1. Decision values: BACK/FWD/LEFT/RIGHT base angles match body-frame semantics.
2. Helper selection: `move_omnidirectional()` receives body-frame angle/speed and zero omega.
3. Global residue: `g_depart_direction` is cleared immediately after snapshot.
4. Flow symmetry: all four cases only select data; one common log, HOLD setup, move, stop, and completion path follows.

**Step 3: Commit the feature**

Use a commit message containing `❗EXCEPTION❗` because this user-authorized feature
adds new tunable speed/time/angle defaults.

# Duct Motion Parameter Banks Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Add independent NORMAL and DUCT runtime banks for every physical motion-control tuning surface while preserving all current values and existing control consumers.

**Architecture:** Keep the current live globals as the compatibility surface. Each owning module saves the live values into its active backend bank and loads the target bank during the single KEY2 armed-state transition, protected by one RT-Thread interrupt critical section.

**Tech Stack:** C, C++, RT-Thread, ARMCLANG V6.24/Keil MDK, PowerShell, Git worktrees.

---

### Task 1: Freeze the live baseline and parameter inventory

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/CODE/speed_control.c`
- Verify: `Project/CODE/speed_control.h`

**Step 1: Record the exact baseline**

Run `git status --porcelain=v2 --branch` and `git log -5 --oneline --decorate` in both main and the feature worktree.

**Step 2: Record live values**

Use `rg -n` to capture profile, position, angle, ramp/brake, speed PID/bias/FF, BODY and straight-bias values from the current worktree.

**Step 3: Verify ownership**

Confirm motion parameters are only defined in `motion_model.c/.h`, speed parameters in `speed_control.c/.h`, and the canonical fan state in `duct_fan_control.c`.

**Step 4: Commit**

No commit; this task is read-only evidence for later value-parity checks.

### Task 2: Add the motion live snapshot banks

**Files:**
- Modify: `Project/CODE/motion_model.c:16-305`
- Modify: `Project/CODE/motion_model.c:2316-2335`
- Modify: `Project/CODE/motion_model.h:221-257`
- Modify: `Project/CODE/motion_model.h:566-704`

**Step 1: Define the owned bank**

Add a private `MotionParameterBank` containing `profile_grid[3][2]`, all `g_pos_*` values,
HOLD/TURN/TURN-Fine fields, and live ramp/brake fields.

**Step 2: Add behavior-preserving DUCT defaults**

Create one explicit DUCT initializer whose values are exact copies of the current worktree. Keep the ordinary live initializers unchanged so NORMAL remains the existing source surface.

**Step 3: Add capture/apply helpers**

Implement field-complete helpers with fixed loops for the profile grid and direct assignments for scalar fields. Do not clamp, normalize or reinterpret values.

**Step 4: Add public initialization/switch APIs**

Implement:

```c
void motion_parameter_banks_init(void);
void motion_parameter_bank_switch_locked(int duct_armed);
```

Initialization captures live NORMAL and seeds DUCT defaults. Switching saves the active live state before loading the target state; `DUCT_FAN_ENABLED=0` normalizes every request to NORMAL.

**Step 5: Route ramp/brake through live fields**

Replace only the `MAX_ACC_LINEAR`, `MAX_ACC_ANGULAR`, `BRAKE_ACC_BOOST_LINEAR` and
`BRAKE_ACC_BOOST_ANGULAR` consumption sites with the corresponding live variables. Keep feature gates and safety limits common.

**Step 6: Static verification**

Use `rg` to prove every field appears in the DUCT initializer, capture helper and apply helper exactly once, and that all previous live consumers still use the same exported names.

### Task 3: Add the speed live snapshot banks

**Files:**
- Modify: `Project/CODE/speed_control.c:130-184`
- Modify: `Project/CODE/speed_control.c:310-370`
- Modify: `Project/CODE/speed_control.h:155-185`

**Step 1: Define the owned bank**

Add a private `SpeedParameterBank` containing `pid[4][4]`, `setpoint_bias[4][4]`,
`static_ff_pwm[4][4]`, FF/CC gains and static-FF HOLD enter/exit thresholds.

**Step 2: Add behavior-preserving DUCT defaults**

Create a typed DUCT initializer by copying every current speed value, including the latest `100 PWM` static-FF table.

**Step 3: Add capture/apply helpers**

Copy all four directions and all four wheels with fixed bounds based on existing constants; copy scalar fields explicitly.

**Step 4: Add public initialization/switch APIs**

Implement:

```c
void speed_parameter_banks_init(void);
void speed_parameter_bank_switch_locked(int duct_armed);
```

After loading a different bank, call `speed_pid_apply_direction(g_speed_pid_direction)` so the four PID instances receive the new gains without clearing their dynamic state.

**Step 5: Static verification**

Verify current PWA/menu/WiFi direct writes still target the live globals and require no duplicated dispatch branches.

### Task 4: Make fan state the atomic coordinator

**Files:**
- Modify: `Project/CODE/duct_fan_control.c:28-179`
- Modify: `Project/CODE/duct_fan_control.h:116-137`
- Modify: `Project/USER/src/main.c:990-1025`

**Step 1: Initialize banks before asynchronous consumers**

Call both bank initialization functions before `wifi_spi_demo()` can create PWA/WiFi threads and before `Pid_Init()`/PIT startup.

**Step 2: Centralize armed transitions**

Implement `duct_fan_set_armed(int armed)` and route both `duct_fan_toggle()` and `duct_fan_off()` through it.

**Step 3: Protect one complete transition**

Inside one `rt_hw_interrupt_disable()` scope, switch motion, switch speed, update the volatile canonical state and command QTIMER arm/disarm; restore the previous interrupt state afterward.

**Step 4: Preserve behavior**

Do not change KEY2 branches, fan bucket/PWM values, fan lifecycle, PID state, profile progress, ramp state or planner flow.

**Step 5: Verify disabled builds**

Ensure `DUCT_FAN_ENABLED=0` keeps callable no-op KEY2 stubs and does not reference DUCT bank storage.

### Task 5: Keep PWA and documentation truthful

**Files:**
- Modify: `Project/CODE/parameter_wifi_adjustment.c:800-880`
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt`
- Modify: `Project/CODE/duct_fan_control.h`
- Modify: `CHANGELOG.md`

**Step 1: Show the active bank**

Add `NORMAL`/`DUCT` to the existing PWA combo title using `duct_fan_is_armed()` without adding pages or changing combo mappings.

**Step 2: Document RAM semantics**

State that PWA/menu/WiFi edit the active live bank, KEY2 preserves that bank for the current boot, and source defaults are required for persistence after power loss.

**Step 3: Add the changelog entry**

Record included/excluded parameters, atomic switch order, unchanged current values and verification evidence.

### Task 6: Perform project-level structure checks

**Files:**
- Verify all modified source and documentation files.

**Step 1: Four-item checklist**

Explicitly verify: direction/intermediate-value semantics; profile/direction helper inputs; no new cross-thread residual state; symmetric KEY2 on/off and normal fallback flow.

**Step 2: Parameter parity**

Compare every DUCT default against the live `16e03af` value and verify no pre-existing parameter literal changed.

**Step 3: Source checks**

Run `git -c core.whitespace=cr-at-eol diff --check`, scan the bank field matrix, and inspect the final diff for unrelated edits.

### Task 7: Build all relevant configurations

**Files:**
- Temporarily modify and restore: `Project/CODE/project_compile_switches.h`
- Temporarily modify and restore: `Project/CODE/duct_fan_control.h`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1: Default build**

Run a full Keil ARMCLANG rebuild and require the log summary to report `0 Error(s), 0 Warning(s)`.

**Step 2: DUCT disabled build**

Temporarily set `DUCT_FAN_ENABLED=0`, rebuild, then restore and verify no source diff remains.

**Step 3: PWA build**

Temporarily set `PWA_ENABLED=1` and its mutually exclusive alarm-only page to 0, rebuild, then restore all switches.

**Step 4: Final default rebuild**

Rebuild the restored default configuration and archive the final size summary and log path.

### Task 8: Commit the implementation

**Files:**
- Stage only the planned files plus any user changes that appear during implementation, as required by `AGENTS.md`.

**Step 1: Re-read live state**

Re-run status, parameter-value scans and the four-item checklist immediately before commit.

**Step 2: Commit**

Create one implementation commit with `❗EXCEPTION❗` because the change introduces independent parameter values, while stating that all new DUCT defaults are behavior-preserving copies and no existing value was tuned.

**Step 3: Report integration state**

Report feature branch, main and remote commit IDs. Do not push unless the user explicitly requests it.


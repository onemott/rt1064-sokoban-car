# Remove Follower Odometry And KF Chain Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Physically remove the follower-wheel odometry and its dedicated KF fusion chain, leaving four driven-wheel odometry, IMU heading, PoseObserver, and ABS correction as the only production pose path.

**Architecture:** Keep `update_position()` as the single four-driven-wheel kinematic input to `PoseObserver`; keep IMU heading and ABS replay/correction unchanged. Remove all ENCODER_5/6 acquisition, follower trust scheduling, duplicate SimpleKF prediction/debug state, and the turn-drift path that reads the same removed follower hardware. Preserve independent reuse of the former pins by drive-current ADC (`B18/B19`) and duct-fan PWM (`C9/C10`).

**Tech Stack:** RT-Thread C/C++, NXP i.MX RT1064, Keil MDK ARMCLANG V6.24, PowerShell, Git worktree.

---

### Task 1: Freeze Baseline And Classify Consumers

**Files:**
- Inspect: `Project/CODE/speed_control.{c,h}`
- Inspect: `Project/CODE/motion_model.{c,h}`
- Inspect: `Project/CODE/semantic_solver_port.{cpp,h}`
- Inspect: `Project/CODE/duct_fan_control.{c,h}`
- Inspect: `Project/CODE/i_loop_ctrl.c`

**Step 1:** Record `main`, all worktrees, the user `motion_model.c` diff, and its SHA-256.

**Step 2:** List every `ENCODER_5/ENCODER_6`, `FOLLOWER_*`, follower state/API, and `simple_kf` consumer with `rg`.

**Step 3:** Classify `ENABLE_TURN_DRIFT_CORRECTION`: it is logically separate but physically reads ENCODER_5 on the removed right follower wheel, while `B18/B19` are now drive-current ADC inputs. It therefore has no independent sensor after follower removal and must be deleted rather than retained as an invalid fallback.

**Step 4:** Confirm ENCODER_6 uses `C9/C10`, now owned by duct-fan PWM, so follower timer initialization/clearing must disappear.

### Task 2: Remove Hardware Acquisition And Consumers

**Files:**
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/CODE/speed_control.h`
- Modify: `Project/USER/src/isr.c`
- Modify: `Project/USER/src/main.c`
- Modify: `Project/CODE/display_demo.c`
- Modify: `Project/CODE/duct_fan_control.h`
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt`

**Step 1:** Delete ENCODER_5/6 definitions, globals, initialization, acquisition, accumulation, clearing, and display consumers.

**Step 2:** Delete the ISR follower/KF update and phone/PWA follower/KF diagnostics.

**Step 3:** Keep four active encoder reads, accumulation, clear order, speed PID, current ADC, and duct-fan PWM unchanged.

### Task 3: Collapse Motion To PoseObserver

**Files:**
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/My_all_headfile.h`

**Step 1:** Delete `FOLLOWER_DISABLED`, `FOLLOWER_AS_ODOM_CURRENT`, `POSITION_SOURCE_KF_ENABLED`, follower trust macros/state/APIs, follower pulse conversion, follower baselines, wheel-displacement comparison state, and all reset/status/shell consumers.

**Step 2:** Delete duplicate SimpleKF prediction/reset/debug branches. Make the direct snapshot use `current_position` unconditionally when PoseObserver is disabled.

**Step 3:** Preserve the four-wheel inverse kinematics, body-direction corrections, `current_position`, PoseObserver prediction, ABS anchoring/replay/residual correction, IMU `current_angle`, and 20 ms outer position loop byte-for-byte except stale comments.

### Task 4: Remove Solver Drift And Trust Hooks

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/USER/src/main.c`

**Step 1:** Delete follower trust externs, selection, logging, inherited-angle trust counters, and shell/test writes while preserving bucket and speed-direction selection.

**Step 2:** Delete `ENABLE_TURN_DRIFT_CORRECTION`, its ENCODER_5 accumulator, anchor/correction helpers, and guarded call sites.

**Step 3:** Verify Classic, Semantic, Bomb, and fallback still share `execute_plan_step_by_step()` without new branches.

### Task 5: Delete SimpleKF And Keil Entries

**Files:**
- Delete: `Project/CODE/simple_kf.c`
- Delete: `Project/CODE/simple_kf.h`
- Modify: `Project/MDK/RT106X.uvprojx`
- Modify: `Project/MDK/RT106X.uvoptx`

**Step 1:** Remove both SimpleKF source/header entries from every Keil target and user-option file.

**Step 2:** Prove no live source or project file references deleted files or APIs.

### Task 6: Update Current Documentation

**Files:**
- Modify: `AGENTS.md`
- Modify: `docs/competition-brief.md`
- Modify: `CHANGELOG.md`

**Step 1:** Replace current architecture claims with the sole production pose chain.

**Step 2:** Add one top CHANGELOG record; do not rewrite historical entries or experiment archives.

### Task 7: Verify And Commit

**Files:**
- Verify: all modified/deleted files
- Record: `docs/实验日志/20260713/remove-follower-chain/Keil完整重编译.log`

**Step 1:** Run scoped zero-residual `rg` checks over live source/config/current docs, separately acknowledging immutable historical matches.

**Step 2:** Verify `.uvprojx` and `.uvoptx` contain no deleted SimpleKF entries; run `git diff --check`.

**Step 3:** Explicitly check: decision values unchanged; helper/direction compensation unchanged; no stale globals/externs/reset/link symbols; four directions and fallback use the same four-wheel structure.

**Step 4:** Run `D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -j0 -o <log>` and wait for `0 Error(s), 0 Warning(s)`.

**Step 5:** Record Code/RO/RW/ZI and SHA-256 of `Project/MDK/Objects/RT106X.axf`.

**Step 6:** Stage all task changes plus the carried user `motion_model.c` edit. Commit once with a temporary UTF-8 message file via `git commit -F`, explicitly marking `含用户手动改动`.

**Step 7:** Verify the worktree is clean; do not merge `main` and do not push.

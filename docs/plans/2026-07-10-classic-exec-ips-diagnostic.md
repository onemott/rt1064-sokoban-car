# Classic Exec IPS Diagnostic Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 在 IPS_phone 第 14 行锁存显示 `ClsErr:5` 的执行阶段、底层运动结果和关键坐标，并可用独立编译宏完全关闭。

**Architecture:** 在 C 兼容 bridge 头文件中定义诊断开关、阶段枚举和只读快照接口；求解器只在 Classic 执行失败出口写入结构化快照，下一次 Classic 求解入口清零。`main.c` 周期读取快照并把原有 `ClsErr:5` 单行扩展为紧凑诊断，不占用已经由 `CSTAT/ADIAG` 使用的第 19 至 22 行。

**Tech Stack:** RT1064 firmware, ARMCC-compatible C/C++, RT-Thread, IPS_phone display API.

---

### Task 1: Define the compile-time diagnostic contract

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/semantic_manual_bridge.h`

**Step 1:** Add the single-source `CLASSIC_EXEC_IPS_DIAG_ENABLED` project switch, defaulting to `1`.

**Step 2:** Under the switch, define the failure-stage enum, snapshot structure, and C-linkage read/label APIs in the C-compatible bridge.

**Step 3:** Verify that setting the switch to `0` removes all diagnostic declarations and callers through matching `#if` guards.

### Task 2: Latch every Classic execution failure exit

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Step 1:** Add interrupt-protected reset, latch, snapshot-read, and compact-label helpers under the switch.

**Step 2:** Reset the snapshot at `classic_solve_greedy()` entry.

**Step 3:** Latch pending-recenter, movement-call, rejected movement result, recenter-queue, pose-sync, and manual-pause failures before their existing `return false` statements.

**Step 4:** Add a generic fallback at the Classic caller without overwriting a more specific latched reason.

### Task 3: Render the compact diagnosis on IPS_phone

**Files:**
- Modify: `Project/USER/src/main.c`

**Step 1:** Read the snapshot only when `g_classic_error_code == CLS_ERR_EXEC_FAIL`.

**Step 2:** Render movement failures as `C5:<stage>/<result> T<row>,<col>`.

**Step 3:** Render pose mismatch as `C5:POSE E<row>,<col> A<row>,<col>`.

**Step 4:** Preserve the existing `ClsErr:<code>` rendering for codes 0-4 and when the diagnostic macro is disabled.

### Task 4: Verify and commit

**Files:**
- Verify: `Project/CODE/semantic_manual_bridge.h`
- Verify: `Project/CODE/semantic_solver_port.cpp`
- Verify: `Project/USER/src/main.c`

**Step 1:** Run `git diff --check`.

**Step 2:** Search all `execute_plan_step_by_step()` false exits and confirm each active non-PP exit has a matching latch.

**Step 3:** Inspect the macro-off preprocessor shape and confirm display behavior falls back to the original line.

**Step 4:** Do not run vehicle scripts or simulation; report that Keil/board verification remains with the user.

**Step 5:** Complete the project four-item checklist, stage the feature plus any user changes still present, and explicitly note user manual changes in the commit message only when they are actually included.

### Task 5: Enforce LINE14 single ownership

**Files:**
- Modify: `Project/CODE/WIFI_SPI.h`
- Modify: `Project/USER/src/main.c`
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/CODE/speed_control.h`

**Step 1:** Mark `IPS_LINE14` as reserved for the `main.c` Classic error block.

**Step 2:** Remove LINE14 from identification history and reduce the history capacity to the five remaining slots.

**Step 3:** Make generic overlay clearing skip LINE14 so race-mode refresh cannot blank the diagnostic.

**Step 4:** Remove the dormant speed-loop LINE14 RPM writer and stale commented writers.

**Step 5:** Search the full active source tree and verify that every remaining LINE14 write belongs to the Classic error block.

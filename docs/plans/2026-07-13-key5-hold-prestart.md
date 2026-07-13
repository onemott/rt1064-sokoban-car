# KEY5 Departure HOLD Prestart Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 正式 KEY5 发车在现有 100ms 航向重置后，先执行 500ms 静止 HOLD，再触发平移发车。

**Architecture:** 使用现有 KEY5 同步控制流，在 HOLD 角度环开启与 `trigger_leave_start_zone()` 之间加入固定毫秒等待。等待只放在正式 KEY5 的编译期 `#else` 分支，不进入位置环实验或自动二次发车线程。

**Tech Stack:** C、RT-Thread、Keil MDK ARMCLANG、RT1064 固件。

---

### Task 1: 增加正式 KEY5 预保持配置

**Files:**
- Modify: `Project/CODE/serial_uart.h:6-12`

**Step 1: 增加具名常量**

在发车区配置中定义：

```c
#define START_ZONE_KEY5_HOLD_PREMOVE_MS (500u)
```

**Step 2: 检查作用域**

Run: `rg -n "START_ZONE_KEY5_HOLD_PREMOVE_MS" Project`

Expected: 定义一次；完成 Task 2 后仅在正式 KEY5 分支引用一次。

### Task 2: 在正式 KEY5 发车前执行 HOLD 预保持

**Files:**
- Modify: `Project/USER/src/main.c:1040-1058`

**Step 1: 保留现有航向重置**

保持以下代码顺序和数值不变：

```c
current_angle_start_flag = 0;
SysAnglePID_flag = 0;
rt_thread_delay(100);
```

**Step 2: 在 HOLD 开启后增加等待**

```c
current_angle_start_flag = 1;
motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
SysAnglePID_flag = 1;
rt_thread_mdelay(START_ZONE_KEY5_HOLD_PREMOVE_MS);
```

等待之后继续原有 `set_pose_observer_enabled(1)`、`semantic_manual_on_wait_map()` 和 `trigger_leave_start_zone()`。

**Step 3: 核对编译期边界**

确认改动位于 `#if POSITION_LOOP_EXPERIMENT_ENABLED` 对应的 `#else` 内，实验 runner 和自动二次发车代码无 diff。

### Task 3: 验证与提交

**Files:**
- Verify: `Project/CODE/serial_uart.h`
- Verify: `Project/USER/src/main.c`

**Step 1: 运行静态检查**

Run: `git diff --check`

Expected: 无输出，退出码 0。

Run: `rg -n -C 8 "START_ZONE_KEY5_HOLD_PREMOVE_MS|trigger_leave_start_zone" Project/USER/src/main.c Project/CODE/serial_uart.h`

Expected: 调用顺序为 HOLD 开启、500ms 预保持、触发发车。

**Step 2: 运行 Keil 全量构建**

Run: `D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -o $env:TEMP\key5-hold-prestart-build.log`

Expected: 构建日志汇总为 0 Error(s)。

**Step 3: 完成四项核对**

- [x] 决策块数值：发车方向和位移计算未改。
- [x] helper 选档正确：profile/bucket/direction helper 未改。
- [x] global 残留：未新增 global，`g_depart_direction` 消费和清零未改。
- [x] 流程/结构 5 路对称：方向五路决策和统一日志/IPS 未改，等待发生在方向决策之前的 KEY5 外层。

**Step 4: 提交**

提交代码、设计与实现计划，commit message 说明正式 KEY5 新增 500ms HOLD 预保持。

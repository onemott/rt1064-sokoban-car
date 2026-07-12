# ABS Internal Policy Cleanup Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 删除 ABS 链中无信息的 `DT/CONF` 元数据和失效兼容壳，同时严格保持固定 50 ms 历史回放、0.95 残差修正及全部安全行为。

**Architecture:** UART8 提交快照只保存摄像头真实提供的连续坐标、派生离散格、接收时刻和序列号。运动层在唯一视觉观测策略中直接采用固定回放时延和固定修正增益，不再把固定策略伪装成逐帧数据。

**Tech Stack:** C/C++、RT-Thread、ARMCLANG V6.24、Keil MDK、PowerShell、Git worktree。

---

### Task 1: 固化现有行为基线

**Files:**
- Inspect: `Project/CODE/serial_uart.{c,h}`
- Inspect: `Project/CODE/motion_model.{c,h}`
- Inspect: `Project/USER/src/main.c`
- Inspect: `Project/CODE/semantic_solver_port.cpp`

**Step 1:** 扫描 `dt_ms/conf/openmv_abs_dt_ms/openmv_abs_conf/visual_delay_bias` 的全部定义和消费者。

**Step 2:** 记录固定回放为 50 ms、固定修正增益为 0.95，以及正式调用点。

**Step 3:** 确认工作区无用户未提交改动。

### Task 2: 收敛 UART ABS 快照

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/serial_uart.h`

**Step 1:** 从全局状态、提交快照、调试快照和相关 API 中删除 `dt_ms/conf`。

**Step 2:** 保留 CRC、边界、ADIAG、stale、奇偶序列保护和派生离散格。

**Step 3:** 扫描头文件和调用点，确认没有 ABI 残留。

### Task 3: 内联固定观测策略

**Files:**
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/CODE/motion_model.h`

**Step 1:** 以 `ABS_FIXED_REPLAY_DELAY_MS=50` 替代动态 `dt_ms` 解析、bias 和时延夹紧。

**Step 2:** 删除数值置信门和上下限策略，以 `ABS_FIXED_CORRECTION_GAIN=0.95f` 保持残差数学行为。

**Step 3:** 删除失效的 `visual_delay_bias` shell 命令和对应日志。

**Step 4:** 核对观测器历史节点、最大修正距离和回放顺序逐句不变。

### Task 4: 同步消费者与文档

**Files:**
- Modify: `Project/USER/src/main.c`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-12-openart-abs-protocol-alignment-design.md`
- Modify: `CHANGELOG.md`

**Step 1:** 删除伪逐帧时延/权重显示和日志参数，保留 ABS 年龄、序号和固定回放提示。

**Step 2:** 更新旧设计文档，说明内部字段已进一步收敛但数学行为未变。

**Step 3:** 在 CHANGELOG 顶部记录行为保持型清理和板测边界。

### Task 5: 验证与提交

**Files:**
- Verify: all changed files

**Step 1:** 运行旧符号全仓扫描，预期正式源码无 `openmv_abs_dt_ms/openmv_abs_conf/visual_delay_bias`。

**Step 2:** 运行结构检查和 `git diff --check`。

**Step 3:** 使用 Keil ARMCLANG V6.24 全量 Rebuild，预期 `0 Error(s), 0 Warning(s)`。

**Step 4:** 审查差异，确认没有运动参数、PID、视觉阈值或无关文件变化。

**Step 5:** 提交原子改动；板端只需回归正常握手、开局校正、图片观察点精校准、map_2/3/4 和 Phase 3 dock 返航。

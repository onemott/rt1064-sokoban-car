# Collision Margin Degraded Branch Removal Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 删除碰撞距离补偿不再使用且无法闭环的退化分支，固定比赛求解器使用当前已生效的绝对浮点目标与 pending recenter 机制。

**Architecture:** 保留 `ODOM_ONLY_MOTION_ENABLED` 对底层浮点执行器的选择，但比赛求解器不再由运行时 A/B 开关退回 `move_by_string()`。A/B/D 回中心固定使用事务式 pending 状态，同向首步合并，否则先回整数格中心；不再提供立即回中心的编译组合。

**Tech Stack:** ARMCC/Keil C++、RT-Thread、现有 `SemanticSolver` 与运动模型接口。

---

### Task 1: 固定比赛求解器浮点目标链

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. 删除 `semantic_target_float_motion_enabled()` 的运行时选择宏。
2. step-by-step 与休眠 Pure Pursuit 的 PUSH 执行统一调用 `semantic_execute_target_float()`。
3. 删除比赛求解器内 offset 动作退回 `move_to_position()` / `move_by_string()` 的分支。
4. 保留 `move_by_string()` 本体和 shell/手动调试用途，不改变通用运动 API。

### Task 2: 固定事务式 pending recenter

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

**Steps:**
1. 删除 `COLLISION_MARGIN_RECENTER_MERGE_ENABLED` 宏。
2. 删除立即回中心 `#else`，固定 defer、flush、同向合并逻辑。
3. 删除 PUSH 执行后的宏条件清零分支，保持当前启用配置行为。
4. 保留失败后 pending 状态，仅在物理回中心成功后清除。

### Task 3: 文档、结构核查与提交

**Files:**
- Modify: `CHANGELOG.md`

**Steps:**
1. 顶插退化分支删除说明，明确四个 margin 数值未修改。
2. 检查旧宏、运行时 fallback 和立即 recenter 分支已无引用。
3. 运行 `git diff --check`，检查活动宏与最终调用形状。
4. 完成项目四项核对：决策数值、helper 输入、pending 残留、各模式流程结构。
5. 提交独立 commit，再以 fast-forward 合并回 `main`。

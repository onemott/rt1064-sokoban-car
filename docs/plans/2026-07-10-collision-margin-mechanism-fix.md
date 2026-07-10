# Collision Margin Mechanism Fix Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 修复 A/B/C/D 四类碰撞距离补偿的送达判定、路径作用域和浮点位姿回中心一致性，同时保持四个现有补偿数值不变。

**Architecture:** 补偿仍属于执行层，但每次应用必须先由离散动作语义判定是否合法。A/C/D 产生的浮点终点通过统一 pending recenter 状态与下一段衔接；Type C 只允许作用于最终逼近前的单个正交转折点，Type B/D 通过活动对象、匹配目标和最后一推判定分流。

**Tech Stack:** ARMCC/Keil C++、RT-Thread、现有 `SemanticSolver` 与 `SimpleVector<Action>`。

---

### Task 1: 收敛补偿语义入口

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

**Steps:**
1. 增加推送对象定位、最后一推、有效匹配送达判定。
2. Type D 只用于活动普通箱子的最终匹配送达；其余 PUSH 使用 Type B。
3. 保持 `PUSH_NORMAL_COLLISION_MARGIN_GRID=0.0f` 和 `PUSH_DELIVER_COLLISION_MARGIN_GRID=-0.5f` 不变。
4. 复核 Classic、Semantic、Bomb 三模式调用形状。

### Task 2: 限定 Type C 作用范围

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. 仅允许 `compensation_move_index`，即最终逼近段前的最后一个正交转折 MOVE 应用补偿。
2. 保留边界、墙、活动箱、TNT 的 `past/corner` 安全检查。
3. 确认 step-by-step 与休眠的 pure-pursuit 实现使用同一判定。

### Task 3: 修复观察和回中心状态

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

**Steps:**
1. 删除会生成 `observe + 2 * margin` 的旧 target 二次后退链。
2. pending recenter 只在物理回中心成功后清除。
3. 禁止不同 pending 静默覆盖；合并前核对 pending center 与逻辑 player。
4. A 与所有非零 PUSH 补偿统一登记回中心状态。

### Task 4: 文档与静态验证

**Files:**
- Modify: `CHANGELOG.md`

**Steps:**
1. 顶插本次碰撞距离机制修复及已知板上验证边界。
2. 运行 `git diff --check`、宏/调用点 `rg` 核查及可用编译器探测。
3. 按项目四项清单核对决策值、helper 输入、global/pending 残留和两条执行器结构对称。
4. 将现有用户手动改动与本次修复一并提交。

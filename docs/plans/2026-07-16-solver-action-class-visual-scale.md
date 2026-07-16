# Solver Action-Class Visual Scale Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 将求解器离散一格/两格视觉首段系数进一步按 MOVE 与 PUSH/EXPLODE 分组，并保持现有数值行为。

**Architecture:** 扩展 `MoveSegmentPreview` 携带动作分类，由统一执行器从 `effective_action` 映射并与补偿前离散步数一起写入。视觉动作开始时把两者锁存，首段 scale helper 按步数和动作类型选择四个独立宏，其他情况保留原兜底逻辑。

**Tech Stack:** C/C++、RT-Thread、ARMCLANG/Keil MDK、`execute_plan_step_by_step()`、视觉引导状态机。

---

### Task 1: 扩展动作元数据

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`

**Step 1:** 定义 NONE、MOVE、PUSH_EXPLODE 三种 `VisualGuideSolverActionClass`。

**Step 2:** 为 `MoveSegmentPreview` 和 `VisualGuideActionState` 增加分类字段。

**Step 3:** 在 begin/reset/clear 和空 preview 路径同步复制或清零分类，避免跨动作残留。

### Task 2: 从统一执行器写入动作分类

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Step 1:** 在碰撞补偿加入浮点目标前继续计算 `abs(dx)+abs(dy)`。

**Step 2:** 使用 `effective_action` 映射分类；MOVE->PUSH 合并段必须映射为 PUSH_EXPLODE。

**Step 3:** 核对纯 MOVE、PUSH、EXPLODE 和合并段都通过同一个 preview 写入点。

### Task 3: 拆分四个首段系数

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`

**Step 1:** 新增一格 MOVE、一格 PUSH_EXPLODE、两格 MOVE、两格 PUSH_EXPLODE 四个宏，初值分别为 `1.05/1.05/1.12/1.12`。

**Step 2:** 扩展 `visual_guide_get_segment_scale()` 参数和选择逻辑；NONE 或非一/两格保持原兜底。

### Task 4: 验证并提交

**Files:**
- Modify: `CHANGELOG.md`
- Include user edit: `Project/CODE/semantic_solver_port.h`

**Step 1:** 运行 `git -c core.whitespace=cr-at-eol diff --check` 和符号/调用点扫描。

**Step 2:** 使用 `D:\UniSoftware\Keil_v5\UV4\UV4.exe` 全量构建 `Project\MDK\RT106X.uvprojx`，要求 `0 Error(s), 0 Warning(s)`。

**Step 3:** 核对决策值、helper 输入、global 残留和执行器各路径结构，补全 CHANGELOG 构建证据。

**Step 4:** 提交隔离分支，commit message 明确包含用户手动参数修改。

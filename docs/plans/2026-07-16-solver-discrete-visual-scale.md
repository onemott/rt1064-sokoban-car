# Solver Discrete Visual Scale Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 让求解器规划的纯 MOVE 按离散一格/两格选择视觉首段增益，一格使用新增系数，两格沿用现有短距系数。

**Architecture:** 扩展现有 `MoveSegmentPreview` 携带补偿前的纯 MOVE 离散格数，并在视觉高层动作开始时锁存。首段 scale helper 优先消费该离散分类，其他动作继续走当前 ABS 欧式距离分类。

**Tech Stack:** C/C++、RT-Thread、ARMCLANG/Keil MDK、现有 `execute_plan_step_by_step()` 与视觉引导状态机。

---

### Task 1: 扩展动作元数据

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`

**Step 1:** 在 `MoveSegmentPreview` 增加 `solver_planned_move_steps`，`0` 表示不分类。

**Step 2:** 在 preview 初始化、空指针清理和 `move_clear_segment_preview()` 中显式清零新字段。

**Step 3:** 在 `VisualGuideActionState` 开始时锁存该字段，reset 时清零，保证多视觉段保持同一分类。

### Task 2: 接入求解器离散格数

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Step 1:** 在 `dx/dy` 已按最终优化动作计算、但所有碰撞补偿尚未加入浮点目标时，计算 `abs(dx) + abs(dy)`。

**Step 2:** 仅对未与 PUSH 合并的纯 `MOVE` 写入 preview；其他动作写 `0`。

**Step 3:** 核对观察箱子的一格 MOVE 即使带 `final_offset` 仍写入 `1`。

### Task 3: 拆分首段 scale

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`

**Step 1:** 新增 `VIS_GUIDE_SOLVER_ONE_GRID_SEGMENT_SCALE_1`，默认引用现有 `VIS_GUIDE_SHORT_SEGMENT_SCALE_1`。

**Step 2:** 扩展 `visual_guide_get_segment_scale()`：首段且离散 1 格返回新宏；离散 2 格返回现有短距首段宏。

**Step 3:** 一格/两格动作直接锁定为 short mode，避免 ABS 欧式距离覆盖；其他动作维持原分类。

### Task 4: 文档与验证

**Files:**
- Modify: `CHANGELOG.md`

**Step 1:** 顶插行为边界和新宏说明。

**Step 2:** 运行 `git -c core.whitespace=cr-at-eol diff --check` 和相关符号扫描。

**Step 3:** 使用 `D:\UniSoftware\Keil_v5\UV4\UV4.exe` 全量构建 `Project\MDK\RT106X.uvprojx`，等待日志确认 `0 Error(s), 0 Warning(s)`。

**Step 4:** 按项目 4 项清单审查并提交，实车验证留给用户完成。

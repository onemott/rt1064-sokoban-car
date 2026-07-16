# 求解器离散格数视觉增益拆分设计

## 目标

求解器动作进入统一执行器后，以本次物理动作段补偿前的离散曼哈顿格数作为视觉首段增益判据：

- 恰好 1 格：使用新增的独立一格首段系数；
- 恰好 2 格：使用对称的独立两格首段系数；
- 其他格数或非求解器入口：由 `VIS_GUIDE_FALLBACK_SHORT_DISTANCE_MAX_GRID` 保留首次有效 ABS 欧式距离分类。

MOVE、PUSH、EXPLODE 和 MOVE->PUSH 合并段使用同一规则。观察箱子的末端 `final_offset`、
PUSH 碰撞补偿、pending recenter 和视觉 ABS 误差都不能改变“一格/两格”的分类。

## 方案比较

1. 从浮点视觉目标和当前 ABS 反推距离：会把碰撞补偿、定位残差重新混入判定，违反离散路径约束。
2. 新增一次性全局分类变量：调用点少，但失败路径容易留下旧值。
3. 扩展现有 `MoveSegmentPreview`：执行器本来就在每次物理动作前设置、所有退出路径后清理，适合携带本次动作段的离散格数。

采用方案 3。

## 数据流

```text
execute_plan_step_by_step
  dx/dy（补偿加入前）
  target_pos（按 MOVE/PUSH/EXPLODE/合并段确定）
      -> MoveSegmentPreview.solver_planned_action_steps = |dx| + |dy|
      -> move_to_grid_visual_guided_float
      -> VisualGuideActionState 锁存
      -> visual_guide_get_segment_scale
           1 格且首段 -> VIS_GUIDE_SOLVER_ONE_GRID_SEGMENT_SCALE_1
           2 格且首段 -> VIS_GUIDE_SOLVER_TWO_GRID_SEGMENT_SCALE_1
           其他       -> 欧式短距兜底/普通系数逻辑
```

`0` 表示零格动作或没有求解器离散分类。MOVE、PUSH、EXPLODE 和 MOVE->PUSH 合并段都会写入
补偿前的离散格数；返航和其他直接运动入口保持原行为。

## 参数边界

一格、两格两个求解器宏初值都引用 `VIS_GUIDE_SHORT_SEGMENT_SCALE_1`，因此命名对齐后默认行为不变。
新的实际数值由用户板测后手动填写，Agent 不代替调参；通用 SHORT 宏继续只表达欧式短距离兜底。

## 验证

- 静态证明各种动作的离散格数都在应用碰撞补偿和 `final_offset` 前生成；
- 静态证明一格和两格首段不读取欧式距离分类结果；
- 静态证明 preview 在正常、失败和清理路径归零；
- ARMCLANG v6 全量构建达到 `0 Error(s), 0 Warning(s)`；
- 实车分别观察 1/2 格 MOVE、1/2 格 PUSH、1/2 格 EXPLODE 接近段、MOVE->PUSH 合并段和 3 格动作。

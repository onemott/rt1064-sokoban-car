# 求解器视觉增益按动作类型拆分设计

## 目标

在既有“补偿前离散一格/两格”维度上增加动作类型维度：

- 普通 MOVE 单独一组；
- PUSH 与 EXPLODE 共用一组；
- 一格、两格各自保留独立首段系数，共四个宏。

四个宏初值继承用户当前的一格 `1.05`、两格 `1.12`，只完成结构拆分，不额外改变行为。

## 方案比较

1. 根据 `move_str` 或目标位置反推动作：耦合执行细节，MOVE->PUSH 合并段容易误判。
2. 增加独立全局动作变量：失败和提前返回路径容易残留到下一动作。
3. 扩展现有 `MoveSegmentPreview`：该对象已在每个物理段前设置、退出后统一清理，可与离散步数一起锁存。

采用方案 3。求解器直接把 `effective_action` 映射为 MOVE 或 PUSH_EXPLODE；因此纯 MOVE 属于 MOVE，
PUSH、EXPLODE 以及 MOVE->PUSH 合并物理段属于 PUSH_EXPLODE。

## 数据流

```text
execute_plan_step_by_step
  target_pos / effective_action（尚未加入碰撞补偿）
    -> preview.steps = abs(dx) + abs(dy)
    -> preview.action_class = MOVE | PUSH_EXPLODE
    -> VisualGuideActionState 同时锁存
    -> visual_guide_get_segment_scale
         一格 + MOVE         -> ONE_GRID_MOVE
         一格 + PUSH/EXPLODE -> ONE_GRID_PUSH_EXPLODE
         两格 + MOVE         -> TWO_GRID_MOVE
         两格 + PUSH/EXPLODE -> TWO_GRID_PUSH_EXPLODE
         其他                 -> 原欧式短距兜底/通用系数
```

动作分类为 NONE 时不消费四个求解器专用宏，继续走原短距兜底逻辑，避免非求解器入口误分类。

## 验证边界

- 静态核对纯 MOVE、PUSH、EXPLODE、MOVE->PUSH 合并段的映射；
- 静态核对 preview/state 正常清理，下一动作不会继承分类；
- ARMCLANG V6.24 全量 Rebuild 达到 `0 Error(s), 0 Warning(s)`；
- 实车板测留给用户，重点覆盖一/两格四种组合以及三格兜底。

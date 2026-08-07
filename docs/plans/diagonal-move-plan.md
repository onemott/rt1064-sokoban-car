# 方案（修订 v2）：多格 MOVE 点到点全局斜向直线平移 — DIAGONAL_MOVE_ENABLED

> 状态：待独立 agent 审核。
> **设计修正（用户反馈）**：v1 把"绕箱走位中相邻两段单格正交 MOVE"合并成 1×1 斜向，
> 会切到箱子 → 错误。本版改为：**只改变"非单格（多格）MOVE"的位移**——把原本横平竖直
> 的 L 形走位，在障碍物（箱子/墙体/bomb/其他）允许的直线通视情况下，合并为一条
> **点到点直线全局斜向平移**。**单格正交走位（绕箱逐格拐弯）不受任何影响**。

## 1. 目标语义（修订后）

- **不动的**：所有单格（1×1）正交 MOVE，尤其绕箱逐格走位。它们永远不被合并成斜向。
- **改变的**：MOVE 走位中，起点与终点不在同一行/列、且位移为**多格**（`|dr|>=2 || |dc|>=2`）
  的情况。原先是"横平竖直"的 L 形（两个正交 straight run），改为在直线通视成立时，
  合并为一条**点到点直线斜向平移**（纯 odom 闭环节点到点，同时驱动两轴直走）。
- **障碍物感知**：斜向直线所经过的**所有格子（含贴角/擦边格子，supercover）**都必须
  无 active box、无墙（`#`）、无 bomb；任一个有 → 拒绝合并，维持原 L 形逐段走法。
- 宏 `DIAGONAL_MOVE_ENABLED=0`（默认）时全部新增分支编译剔除，行为与现状完全一致。

## 2. 关键几何事实（调研确认）

- 规划层 4 连通，MOVE 动作是单格轴向步；`reshape_move_runs_to_low_turns` 把一段连续
  MOVE 替换为低拐弯 L 形（`bfs_path` 4 连通）。因此一个**多格斜向位移 A→B** 在 plan 中
  体现为**两个正交 straight run**（横 + 竖）。
- `move_to_position_internal`（motion_model.c:2893）同时驱动 err_x/err_y 两轴，视觉引导段
  （axis_lock=0 时 seg_delta_x/y 各自非零）即可两轴同时直走；且该路径**每个物理段段前
  判稳新鲜 ABS 并 `pose_observer_reset` 锚定**（motion_model.c:4174 段前锚定 → 4195 驱动），
  即"先锚定后直走"。斜向段复用这条既有链，不新增纯 odom 旁路，避免从陈旧位姿起步漂移。
- 直线经过的格子：用 **supercover（segment–cell 相交测试）**枚举——既含穿过的格子也含
  仅贴角/擦边触碰的格子，恰好覆盖"直线切箱角"的风险（车宽 ~35cm / 格 20cm，贴角即可能
  擦到）。已验证 45° 对角与浅斜对的 supercover 集合正确（scratch g++ 校验）。

## 3. 修改点（全部宏门控）

### 3.1 总开关（已存在，改注释）
`project_compile_switches.h` 的 `DIAGONAL_MOVE_ENABLED` 保持 `(0)` 默认关闭，更新注释为
"多格 MOVE 点到点全局斜向平移"语义，删除旧的"箱子周围一周"约束描述。

### 3.2 辅助（semantic_solver_port，`#if DIAGONAL_MOVE_ENABLED`）
- **删除** `diagonal_move_target_in_box_ring`（不再有"一周"约束）。
- **改** `diagonal_move_segment_clear(point from, point t)` → `diagonal_segment_clear`：
  多格 supercover 直线通视检查——枚举 from→t 的 bounding box 内所有格子，凡与线段相交
  的格子（**Liang–Barsky 线段-方格相交测试，用闭区间 `t0<=t1` 且包含 t=0/t=1 端点**，
  贴角/擦边触碰必须算相交，否则会漏掉"直线切箱角"的格子，重现 v1 缺陷）用
  `collision_margin_cell_blocked(cell, point(-1,-1))` 判障；任一为 active box/墙/bomb → `false`。
  端点 A/B 是车的当前格与目标格（均为空地），纳入检查无害。线段在界内两端点之间，
  supercover 格必然在界内（无 OOB 误判）。
- **新增** `run_is_pure_walk(int begin, int end)`：`begin..end` 内每个单位
  `!final_move_push_merge[k] && plan[k].type==ActionType::MOVE` 才返回 true（纯走位，
  不含 MOVE+PUSH 合并段）。**这是新的辅助，必须在头文件声明 + 本文件定义。**
- 头文件声明同步。

### 3.3 run 构造器：多格斜向合并（execute_plan_step_by_step，builder）
在现有内层 `while` 的 `next_dir != run_dir` 处（`#if DIAGONAL_MOVE_ENABLED`），当
`axis_steps_are_orthogonal(run_dir, next_dir)` 时走"多格斜向合并"分支：
1. 本 run 是**纯走位**：`run_is_pure_walk(straight_index, last_unit_end)`（不把
   MOVE+PUSH 折进斜向）。
2. **扫描次 run 到其终点** `perp_target`（沿 next_dir 方向）：显式以 `scan < plan.size`
   为界；每次先判 `plan[scan].type==MOVE && !final_move_push_merge[scan]` 且方向仍为
   next_dir 才继续（**先查标志再取 `plan[scan+1]`，避免越界读**）；遇非纯走位/观察点即停。
3. 门控：`origin=straight_scan_player` → `perp_target` 的 `dr,dc` 均非 0 **且**
   `abs(dr)>=2 || abs(dc)>=2`（**非单格**，单格 1×1 一律不合并）。
4. 直线通视：`diagonal_segment_clear(origin, perp_target)`（闭区间 supercover）。
5. **观察点用斜线自身的格子检查**：对 `diagonal_segment_clear` 枚举到的每个斜线内点格，
   若 `is_pending_observation_point` 为真则拒绝合并（斜线穿过的格与 L 形不同，必须按
   斜线实际经过的格查，不能只查 L 形格）。
6. 本 run 不携带 `move_reposition` 补偿位移（沿用既有 `get_move_reposition_margin_offset`）。
满足则 `last_unit_end=perp_unit; last_target=perp_target; next_index=perp_unit+1;` 并结束
本 run（斜向 run 不再继续合并）；否则 `break` 维持原轴向走法。

### 3.4 物理执行（走既有视觉引导路径：先锚定后直走）
斜向 run（`dx!=0 && dy!=0`）**不新增纯 odom 旁路**，而是与普通 MOVE 一样走既有视觉引导
执行链（ODOM_ONLY=0）：`semantic_execute_visual_guided_float(vis_target_row, vis_target_col,
0u, &result)`，其中 `vis_target=target_pos+1`（对角线目标）。
- 该路径**每个物理段段前先判稳等待新鲜 ABS 并 `pose_observer_reset` 到 ABS**，再
  `move_to_position_internal` 两轴同时直走（axis_lock=0 时 seg_delta_x/y 各自非零），
  即**"先锚定、后两轴直走"**——正是所需语义，避免纯 odom 段从陈旧位姿起步漂移。
- 段后 `handle_pose_sync_after_motion` 校正语义 player 位置（非段前锚定，两者职责不同）。
- 依赖 `ODOM_ONLY_MOTION_ENABLED=0`；`=1` 时 builder 不做斜向合并（门控 `!ODOM_ONLY`）。
- `move_str` 特判 + `solver_next_dir` 取首字符（仅显示，MOVE 的 axis_lock=0 不消费它）。
- 斜向 run（`abs(dx)+abs(dy)>=3`）不标记单格/多格换向旁路，走主循环判稳+ABS 锚定。

## 4. 回归与校验

- `=0` 全量编译通过（新增引用数 0，`#if/#endif` 配对，`run_is_pure_walk` 亦在宏内）；
  行为与现状（228f3fb）一致。
- `=1` 仅对"非单格 + 直线通视"的走位产生斜向段；单格绕箱走位、L 形遇障走位原样保留。
- supercover 通视已用 scratch g++ 独立样例校验（45°/浅斜对、闭区间贴角箱拒绝、空地放行、
  bomb 拒绝、inactive box 忽略）。
- 板上验证（Keil 全量编译 + 烧录 + COM8 日志）由用户执行；斜向合并后同一走位由两个
  straight run 变为一个斜向 run（视觉引导执行），可在 `[MOVE EXEC]`/走位统计里观察，待贴回日志确认。
- **车上验证注意**：纯 odom 斜向段比两段 L 更长，依赖与既有直线 run 相同的地图净空假设
  （箱距走道 ≥1 格）。若某图 35cm 车宽在 supercover 外缘仍显不足，需加宽 margin
  （另行评估，不在本次范围）。

## 5. 不在本次范围
- 不改规划器 4 连通、运动参数/系数；只加结构性执行分支。
- 不做多 run 阶梯的全段一次合并（只合并首个 L 两 run，其后各段各自执行）。
- 手动模式不接入（同 §5.4 既有旁路）。
- 不改下方 ODOM-offset 路径的 `i==plan.size-1` 判定（非本次改动引入）。

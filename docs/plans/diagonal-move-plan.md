# 方案（v3）：多格 MOVE 分段部分斜向（斜向 + 普通 MOVE 组合绕障）

> 状态：待独立 agent 审核。用户需求：斜向 run 不允许穿过箱子/墙/bomb；面对被挡情况，
> 应"分段部分斜向"——清晰段走斜向、被挡段用普通 MOVE 绕开、再继续斜向，而不是整条
> 大位移退回一个巨大的 L 形。宏 `DIAGONAL_MOVE_ENABLED=1` 时启用，=0 全部编译剔除。

## 1. 问题

现有 v2 行为（`execute_plan_step_by_step` 的 straight-run builder，semantic_solver_port.cpp
15301-15366）：对每个"相邻垂直、合成多格对角位移"的 run 对，仅当**整条直线 A→B 通视**
（supercover 闭区间）才合并成一条斜向；任一处被挡则 `diag_ok=false`，整对退回普通 L。

**缺陷**：长对角位移（A、B 相隔远）若中间只有一个箱子，`reshape_move_runs_to_low_turns`
的低拐弯 `bfs_path` 会给出一个巨大的 2-turn L（如 A→(2,20)→(20,20)，36 格），而斜向合并
又因中间被挡被整体拒绝 → 走 36 格大 L，远非最优。用户要求：清晰段斜走、被挡段普通绕开、
再继续斜走（如 A→(10,10) 斜向，绕 (11,11)，再斜向到 B），大幅缩短。

## 2. 目标语义（分段部分斜向）

对每个**多格对角位移的纯 MOVE 子路径** A→B（`|dr|>=2|||dc|>=2` 且 dr、dc 均非 0，
且整段无待观察点、非 MOVE+PUSH 合并段、无 move_reposition 补偿）：
- 若整条 A→B 通视 → 交回现有 builder 合成单条斜向（v2 逻辑）。
- 若被挡 → 用**"最长清晰斜向前缀 + 普通 bfs 绕障"**重排：
  1. 沿直线 A→B 找**最长清晰斜向前缀点 C**（C 是直线上、首个障碍之前的最后一个清晰格，
     且 A→C 通视、C 非障碍、C 相对 A 为多格对角 `|dr|>=2|||dc|>=2`）。
  2. 发一条**斜向 MOVE A→C**。
  3. 从 C 用 `bfs_path(C, B)`（4 连通、避障）发**普通 MOVE** 到 B。
- **若终点 B 紧邻障碍（box/墙/bomb）且直线被挡/车体擦角**：走"接近格 + 轴向进终点"的
  安全 L——先到与障碍贴 1 格、从 A 通视达（斜向或轴向皆可）、且到 A 最短的接近格 P，再
  轴向平移进 B（对 box/墙/bomb 一视同仁）。直进在车体余量拦截（`diagonal_segment_clear`
  判挡）才进 L；真正通视（车体不擦）仍可一步斜向（尽可能）。接近格允许轴向（如箱(6,8)、
  车(7,14)、去(6,7)、墙(5,7) 时上方 (5,7) 是墙，改从下方 (7,7) 轴向接近 →
  (7,14)->(7,7)->(6,7)，不再绕到箱右 (6,9)）。找不到接近格则退回"前缀 + bfs"。
- 重排结果 = 斜向前缀 + 普通绕障段；builder 会继续把绕障段内通视的 L-pair 再合并成斜向，
  故"绕障后继续斜向"由 builder 承接，最终呈现斜向/普通交错（分段部分斜向）。

## 3. 安全性（每条都硬性保证）

- 斜向前缀 A→C 经 `diagonal_segment_clear`（supercover 闭区间 + **车体碰撞余量**）验证通视
  → 不穿任何 box/墙/bomb（含贴角擦边）；车体余量（障碍中心到线段垂直距离 < 1.0 = 车半宽+
  箱半宽，投影 t∈(0,1) 限定在路径段内）兜底"浅斜线贴箱角、中心线通视但车体擦到"的碰撞。
- 绕障段来自 `bfs_path`（4 连通、避障）→ 不穿障。
- 子路径端点 A、B 是语义 player 位置；重排后的每条 MOVE 落在清晰格、最终到 B，player 跟踪一致。
- 只对"纯 MOVE 子路径、无待观察点、非 MOVE+PUSH、无 move_reposition"重排；其余原样保留。
- 单格（1×1）位移、单轴位移、绕箱逐格走位一律不参与（`|dr|>=2|||dc|>=2` 门控）。

## 4. 修改点（全部宏门控）

### 4.1 新辅助（semantic_solver_port.cpp，`#if DIAGONAL_MOVE_ENABLED`）
- `diag_furthest_clear_on_chord`（局部 lambda）：沿直线 from→to 走主轴步进，返回"首障之前
  的最后一个清晰格 C"，逐格用 `diagonal_segment_clear(from,cand)` + `collision_margin_cell_blocked`
  判定；整条通视则 C=to，首步被挡则 C=from。
- `diag_path_pending_obs`（局部 lambda）：from→to 直线 supercover 格（不含 from）是否含待观察点。

### 4.2 新重排 pass `diagonal_segment_reposition_runs()`（成员函数，execute_plan_step_by_step）
在 `reshape_move_runs_to_low_turns()` 之后、`final_move_push_merge` 之前调用（宏门控，
故 final_move_push_merge 对新 plan 重新计算，无陈旧）：
- 遍历 plan 的 MOVE 动作，识别**最大纯 MOVE 子路径** [A..B]（连续 MOVE 动作，A=段首 player）。
- 门控：`!ODOM_ONLY_MOTION_ENABLED && |dr|>=2|||dc|>=2 && dr!=0 && dc!=0 && 无待观察点 &&
  非 move_reposition`。
- 通过且被挡 → 重排成 [斜向 MOVE A→C] + [bfs C→B 普通 MOVE]；失败则保留原子路径。
- 重排后 `plan = optimizePathNodes(rebuilt, initial_player)`。

### 4.3 保留现有 builder 的"整条通视→单条斜向"逻辑
新 pass 只处理"被挡"情形；整条通视时 builder 仍合成单条斜向（结果等价）。二者共用同一
supercover 通视判定，不冲突；builder 继续把绕障段内通视 L-pair 合成斜向，承接"绕障后续斜向"。

**直行 run 构造守卫**：builder 共线合并处新增判断——若本 run 从起点到当前已是对角位移
（dr、dc 均非 0），说明首段是斜向段，不得再用"主轴折叠"把后续轴向段并进来（否则会把
"斜向段+轴向段"误并为一条直冲终点的对角 run，执行时驱动被挡的对角撞障碍）。正常轴向 run
（dr 或 dc 为 0）此判断恒不触发，行为不变。

## 5. 回归与校验

- `=0`：新 pass、新辅助全部编译剔除，行为与 `228f3fb` 完全一致。
- `=1`：仅对"多格对角 + 纯走位 + 无观察点"的位移做分段重排；其余原样。
- supercover 通视逻辑已用 scratch g++ 校验；新 pass 的贪心/bfs 逻辑由独立 agent 审核。
- 板上验证（Keil 全量编译 + 烧录 + COM8 日志）由用户执行；观察同一走位由大 L 变为
  斜向+普通交错（`[MOVE EXEC]`/走位统计）。

## 6. 不在本次范围
- 不改规划器 4 连通、运动参数/系数；只加结构性重排分支。
- 不做 8 连通全图 A*（本方案是"贪心最长斜向前缀 + 既有 bfs 绕障"，受限但安全、增量小）。
- 手动模式不接入；`ODOM_ONLY_MOTION_ENABLED=1` 时不重排。

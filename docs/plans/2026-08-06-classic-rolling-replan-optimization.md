# Classic 求解器滚动重规划优化方案（不降质）

> 目标：在不改"选择结果"与"执行结果质量"的前提下，消除重复计算与多余物理折腾。
> 本文档基于 `semantic_solver_port.cpp` 实际代码逐点核实，所有行号为当前工作区实际值。
> **重要更正**：深入核实后发现，`solve_subtask_by_pos` 内部已存在 `s_subtask_cache[16384]`
> 全路径 memo 缓存（4066-4276），故"执行块重复 A*"在多数情况下是**缓存命中**，并非全量重算。
> 本方案据此重估每项优化的真实收益。

---

## 0. 现状盘点（先摸清"钱花在哪"）

### 0.1 滚动重规划的耗能结构（`classic_solve_greedy`, 20635 起）

每轮 `while(true)` 依次开销：

| 步骤 | 位置 | 开销量级 | 是否每轮全量 |
|------|------|---------|-------------|
| 收集活跃箱/自由目标 | 20646-20657 | O(box+target) | 必做，可忽略 |
| **cost 矩阵重建** | 20670-20689 | **nb×nt 次 `solve_subtask_by_pos`** | 每箱每目标一次 A*（或命中缓存） |
| BFS 目标距离表 | 4853-4895 | 每目标一次纯墙 BFS | 受 `s_cached_goal_*` 控制 |
| 炸弹判断 | 20900-20940 | 数次 A*/BFS | 仅死锁/增益时 |
| Hungarian | 20943-20946 | O(n³) | 必做，可忽略 |
| joint 序 | 20962-20979 | 指数（仅 nb≤3） | 受 `CLASSIC_JOINT_EXACT_MAX_ACTIVE` 门控 |
| **执行块二次 A*** | 21501 | 一次 `solve_subtask_by_pos` | **与 cost 矩阵同对、同 flag** |

### 0.2 关键事实：`s_subtask_cache` 已存在

`solve_subtask_by_pos`（3983）内部维护一个 16384 项的环形缓存 `s_subtask_cache`（4066），
命中键为（4214-4222）：
```
layout_epoch == current           // 墙布局一致才复用
env_hash == current               // rows/cols/wall/start/target/player/obstacle 哈希
start_pos / target_pos / player_pos
(box_char=='*') == (box_char=='*')  // 炸弹任务区分
is_bomb_task
direct_l_rewrite == s_enable_subtask_direct_l_rewrite
vehicle_route_cost == use_vehicle_route_cost
```
命中时**返回存储的完整 path**（4233-4241），并同步 `last_subtask_deadlock_*`。
`layout_epoch` 由 `solver_cache_sync_layout`（134）按整张 grid 比对墙体生成，墙变则 epoch 变 → 缓存整体失效。

**推论**：
- **执行块 21501 与 cost 矩阵 20681 用的是 `solve_subtask_by_pos_with_inactive_retry`，flag 均默认 `true`（3811）**。
  只要 `player`、`start/target`、其余 active box 位置**没变**，执行块对 (bi,ti) 的 A* 会**命中 cost 矩阵刚存的缓存**，几乎零成本。
- 因此"执行块重复 A*"的**真实浪费远小于表面**——它只在缓存被 evict（16384 环形绕回）或 player/布局改变时才是真重算。
- **`last_subtask_deadlock_*` 的跨调用语义**：缓存命中时同步该值（4223-4225），意味着 cost 矩阵里探测出的死锁信息会"泄漏"给后续调用，这是**既定行为**，优化时不得破坏。

### 0.3 因此，本方案的优化点要重新分级

真正有意义的优化，不是"砍掉执行块那次 A*"（它已命中缓存），而是：

- **A. 让"墙不变"时 BFS 目标距离表真正复用**（现被 20638 每轮强制作废）。
- **B. 让环形 `s_subtask_cache` 命中率更高 / 更大**（真正减少"重算"）。
- **C. 顺路推段**（放宽直线连推为局部段），减少物理折腾。
- **D. 减少"每轮全矩阵重建"中真正冗余的部分**（已验证仅 player 变、其余不变时的增量）。

---

## 优化点 A：BFS 目标距离表在墙不变时复用（纯计算，零降质）

### 现状
- `goal_dist_tbl`（4813）是**纯墙 BFS 距离表**（4860 `if (wall_grid[np.x][np.y]) continue;`，不回避箱子）。
- 缓存 `s_cached_goal_target / _rows / _cols / _wall_grid / _dist`（3842-3847）在 4861-4889 写入，命中条件 4816-4837：`target_pos 相同 && wall_grid 逐格相同`。
- **（已 P0-A 实施）** 原 greedy 每轮开头 `s_cached_goal_target = {-1,-1}`（20638）无条件强制作废，即使墙本轮没变——**已删除**。
  现由 4816-4837 的真实逐格比对决定复用：墙不变 → 命中；炸弹炸墙 → `goal_environment_matches=false` → 自动重建。

### 问题
墙体在**没有炸弹炸毁**时是**常量**（`wall_grid` 只由 `grid[r][c]=='#'` 决定，4291-4295）。炸弹 EXPLODE 才会改墙（`apply_blast_to_grid`）。所以：
- 无炸弹关卡：墙从第一轮到最后一轮**完全相同**，BFS 目标表**理应整局复用**，却被每轮强制作废重算。
- 有炸弹关卡：只有"炸墙的那一轮"之后墙才变，其余轮墙不变，同样被无谓作废。

### 优化（不降质）
- **删除 20638 的强制 `s_cached_goal_target={-1,-1}`**，让缓存完全依赖 4816 的**真实逐格比对**决定是否复用。
- 这样：墙没变 → 命中上一轮的目标表，省一次 O(rows×cols) BFS；墙被炸 → 比对失败 → 自然重建。**选择结果完全不变**（因为 BFS 表内容若复用，与重算一字不差；若墙变则比对失败走重算分支）。

### 验证
- 在 `sector` 级别：`s_cached_goal_wall_grid` 与当前 `wall_grid` 逐格相等的判定（4816-4830）已保证"墙变了不用旧表"。删除强制作废后，行为退化为"靠 4816 判断"，是**严格安全**的。

### 风险
- 无。这是四个优化点里最干净的一处。

---

## 优化点 B：提升 `s_subtask_cache` 命中率 / 扩容（纯计算，零降质）

### 现状
- 16384 项环形缓存（4066），8192 桶（4067）。evict 是环形覆盖（4250-4254）。
- 命中键含 `player_pos`（4218）——**player 变，则同 (start,target) 也 miss**。

### 问题诊断
cost 矩阵每轮对 nb×nt 调 `solve_subtask_by_pos`。真正使它 miss 的是：
1. **player 变化**：每轮执行后 `player = res.new_player_pos`（21551/21589），下一轮所有 (box,target) 的 A* 起点不同 → 整片 miss。
2. **环形 evict**：16384 条在 nb×nt 大 + joint 递归 + 炸弹探测下可能绕回挤掉。

### 优化（不降质）—— 已做专项可行性分析（3 轮，含两轮独立 agent 审判）

> 结论见 `docs/plans/2026-08-06-b1pp-b1prime-final.md`。核心：(H) 箱可达性与 player 解耦**不成立**，
> 且 B1''（分量降维）因"精确代价与分量抽象冲突"而**不可行（会降质）**。

- **B1（按箱向量缓存 + 把 player 从键剔除）→ 否决**。
  - 已证实：A* 状态 4D `(box,player)`(5038)，推箱要求 player 绕过 `other_boxes`(5046-5051/5509) 走到 push 位(5643-5666)，
    而 `other_boxes` 常量（函数体零写入）。同一 (box,target,other_boxes) 仅因 player 起点连通性不同而成败不同 → 跨 player 复用会**错误复用**、降质。
  - 缓存键/哈希三重绑定 player（4140/4218/4262），同 (box,target) 不同 player 必然 miss。
- **B1''（按 player 可达分量降维缓存）→ 否决（会降质）**。
  - `walk_grid_steps`(5669) 进入 g(5759→5801)，分量粒度丢失精确代价 → **破坏 A* 最优性**；这不是"成本高"，是数学上不降质就不可能。
  - visit 表 per-run versioned(5002-5006)，跨调用即使改维度也不可复用；action 池存精确坐标(5857-5867)。
- **B1'（扩容）→ 可行，收益中等，值得做**。`SUBTASK_CACHE_CAPACITY` 16384→更大。
  - 真实复用源：`classic_compute_real_cost`(19430) 与 `classic_compute_raw_cost`(19443) 近相同，对同 (box,target,player) 都调 `solve_subtask_by_pos_with_inactive_retry`；assignment(20033/20785/21318) 与 bomb-unblock 重建循环也会重复调用。
  - 注：`s_compare_box_route_costs`(3812) 从不赋 true，legacy/vehicle 双跑(4011-4063) 是**死代码**，不是 B1' 收益源。
- **B3（evict 按价值淘汰）→ 不立项**（启发式难证不降质）。
- **折中 (a) 限制版（可选）**：缓存"player 无关的箱拓扑死锁"失败剪枝（`dl_for_target` 5623-5634 / 死路 mobility 5690/5781），零降质，成本低，比 B1'' 更高性价比。仅限箱死锁，**不可**缓存所有失败（player 不可达的失败跨 player 会误用）。

### 验证
- dry_run 跑同一 map，对比改动前后 `s_subtask_cache` 命中计数（现有 `[SDBG] Subtask cache hit` 日志，4227）与 `Solve ended` 帧数完全一致。

---

## 优化点 C：顺路推段（放宽直线连推为局部段，运动优化）

### 现状
`classic_extend_straight_execution_plan`（19290）要求：
- 第二箱 `next_result.path` **整条**都沿 `straight_dir`（19397 `dir != straight_dir` break）。
- 第二箱**最终到达自由目标**（19408-19409 `completed_target < 0` break）。
- 第二箱推完 `active=false`（19414）。

### 你提出的推广（合理）
> 第二箱虽不全程直线到目标，但"要走的下一步 PUSH 方向"恰在 `straight_dir` 上，可否顺路推一段？

**结论：可以，且与现有 Semantic 机制完全对称。** 代码里已有 `truncate_to_first_push_segment`（10098）
和 `semantic_box_prefix_preserves_known_reachability`（10547）实现了"推一段 + 校验不破坏其余箱可达性"。

### 新逻辑（C1：Classic 顺路推段）
参考 Semantic 的 `truncate_to_first_push_segment`，把 `classic_extend_straight_execution_plan` 从"整箱直线+到点"放宽为：
1. 对第二箱 `next_result.path`，取**沿 `straight_dir` 的连续 PUSH 前缀段**（可复用 `truncate_to_first_push_segment` 思路，或新增 `truncate_to_straight_push_prefix`）。
2. 该段内的每个 PUSH 方向 == `straight_dir`。
3. 推完该段，第二箱**不一定** active=false（保留 active，只更新 pos）。
4. **安全校验**：仿照 `semantic_box_prefix_preserves_known_reachability`（10547），在"第二箱被推到新位置"的假设下，验证**其余 pending 箱的可达性不变**。若变，放弃顺路段，回退为"只推第一箱"。
5. 顺路段执行后，仍 `continue` 回 loop 重规划（第二箱位置变了，下一轮 cost 矩阵自然反映）。

### 关键约束（为什么不能无限顺路）
- 第二箱被推离原障碍位后，**它会成为别的箱 A* 的障碍**（4282-4284 `other_boxes`）。
  所以顺路段**必须短**（STEP 级），且推完立即重规划——这正是"滚动"的意义。
- **不能顺路把第二箱推到目标再继续**，因为那等于"第二箱完成"，会改变 `classic_target_occupied` 与后续 assignment，必须走完整重规划，不能"顺手"完成。

### 收益
- 减少一次"掉头/绕行"（物理折腾），同一箱路径质量不变。
- 与 Semantic 的 `truncate_to_first_push_segment` 对称，代码可复用其安全校验模式。

### 风险 / 验证
- 需在 `debug_stats` 下对比顺路段前后 replay 帧数（帧数应**减少**或不变，因为少了物理动作）。
- 需证明"其余箱可达性"在顺路段后不被破坏（用 10547 的 probe 逻辑）。

---

## 优化点 D：全矩阵重建的增量（墙不变/箱不变的边界论证）

### 你的问题
> Q1②：全矩阵重建基本必要，能否在"无炸弹炸毁、墙不变"时做计算量优化？

### 精确论证
- 每轮重建 `cost[b][t]`（20681）调 `solve_subtask_by_pos`。它的结果依赖：
  - `start_pos`（box 位置）
  - `target_pos`
  - `other_boxes`（其余 active box 位置，作为障碍）
  - `player`（walk 起点）
- **每轮真正变化的只有**：被送达箱 bi（active→false）、被送达目标 ti（occupied）、`player`（新位置）。
- **其余 box 的位置没变**，所以对"不含刚送达箱/其余箱障碍环境未变"的 (b,t)，
  **若 `player` 也没变，A* 结果必然相同** → 缓存应命中（优化点 B 已覆盖）。

### 真正可省的部分
- **只在 `player` 变化时**，所有 (b,t) 的 A* 起点变 → 缓存 miss。
  但 sina的 walk 段才会因 player 变而不同；**箱可达性（能否推到 target）可能不变**。
- 若采纳 B1（按箱向量缓存、分离 walk 段），则可跳过"箱可达性重算"，只重算 walk。
  **这是唯一能实质减少全矩阵重算的路径，但结构改动大、风险高**，需先做可行性验证。

### 结论
- **不降质前提下的安全增量**：靠 B2 扩容 + B 缓存命中机制，已能吸收大部分"墙不变"冗余。
- **真正"跳过全矩阵"的增量**（D）依赖 B1 的"箱可达性与 player 解耦"假设，需专项验证，**不建议第一版**。

---

## 优先级排序与验收

| 优先级 | 优化 | 类型 | 变更面 | 降质风险 | 验收 |
|--------|------|------|--------|---------|------|
| **P0** | A. 删除 20638 强制 BFS 缓存作废 | 纯计算 | 1 行 | 无 | **已实施**；墙不变时 BFS 表命中；map_2/3/4 dry_run 帧数不变 |
| **P0** | B1'. `SUBTASK_CACHE_CAPACITY` 扩容 | 纯计算 | 1 行 | 无 | 命中率↑，evict 减少；帧数不变 |
| **P1** | C1. Classic 顺路推段 | 运动 | 中（仿 10098/10547） | 需安全校验 | 帧数≤现状；其余箱可达性 probe 通过 |
| **P2-可选** | (a)限制版：缓存 player 无关箱死锁失败剪枝 | 纯计算 | 小 | 无 | 仅箱拓扑死锁；dry_run 失败剪枝命中 |
| **否决** | B1 / B1''（按箱向量/分量缓存，把 player 从键剔除或降维） | 结构 | — | **会降质** | H 不成立；B1'' 精确代价与分量抽象冲突 |

> P2 专项结论（3 轮，见 `b1pp-b1prime-final.md`）：B1/B1'' **不可行（会降质）**；
> B1'（扩容）**收益中等、值得做**，真实复用源是 cost 矩阵 real/raw(19430/19443) 重复调用；
> 折中 (a) 限制版（仅箱拓扑死锁）零降质可选；真正的"墙不变收益"是 P0-A（已实施）。

---

## 与 AGENTS.md 的合规核对

- **不降质**：P0 两项只删冗余/扩容，不改变任何选择与路径；C1 有安全校验兜底；B1/B1'' 已 3 轮专项论证否决（见 `b1pp-b1prime-final.md`），折中 (a) 限制版仅箱死锁可选。
- **参数/系数**：本方案不触碰任何 `*_PCT / *_CORRECTION / *_DEC / MAX_* / POS_KP / POS_KD` 等调参数值。
  `SUBTASK_CACHE_CAPACITY` 是**结构性容量常量**（同 `SUBTASK_NODE_POOL_CAP`），非调参，可改（AGENTS.md §4 "结构性预编译开关仍可加"）。
- **日志**：新增观察日志（如 B2 命中率）必须纳入现有 `debug_stats` 门控（AGENTS.md §4 日志规则），默认关闭。
- **回归基线**：改后用 `sdbg_load map_2/3/4` + `sdbg_solve` dry_run 验证帧数/求解不变；新 map 6/7/8 测新问题。
- **改动边界**：本方案为结构优化，不属"参数由用户改"范畴；但落码前按 AGENTS.md §4 先与用户确认方案。
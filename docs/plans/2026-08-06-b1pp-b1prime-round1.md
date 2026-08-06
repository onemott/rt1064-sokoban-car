# P2 专项分析：B1''（player 可达分量降维）与 B1'（扩容）—— 第 1 轮

> 状态：**第 1 轮自研**。将交由独立 agent 审判（第 2 轮），再由另一个 agent 审判第 2 轮（第 3 轮）。
> 目标：对 B1'' 与 B1' 拿到正确可靠结论。

---

## 1. 对象定义

- **B1''**：把 `solve_subtask_by_pos` 的 A* 状态从 `(box, player_coord)` 改为 `(box, player_reachability_component_id)`，
  使"箱可达性"在**分量粒度**与 player 精确坐标解耦，从而跨 player 起点复用缓存。
- **B1'**：仅扩大 `s_subtask_cache` 容量（16384→更大），改善"轮内/同态命中"存活。

---

## 2. 代码事实（第 1 轮核实）

### 2.1 A* 状态转移：`p_pos = box 旧位置`（关键）

行 5803：`next_node.p_pos = curr.b_pos;` —— **每次 push 后，玩家新位置 = 箱子的旧位置**，
完全由箱子轨迹决定，**与玩家起始位置无关**。

### 2.2 player 只在"初始 walk"出现

- 第一次 push 前，玩家需从 `player` 起点 walk 到 push 位（5113-5129 / 5643-5666）。
- 之后每次 push 的玩家位置由 5803 决定，不再依赖初始 player。
- walk 用 `player_seen`(BFS 可达位图) + `player_parent_code`(最短路径)（5458-5537）。

### 2.3 辅助表都不依赖 player

`box_mobility_grid`(4309-4340)、`dl_for_target`(4342-4350)、`ws_static`/`prefix_blk_*`(4352-4369)
全部只依赖 `wall_grid + box_bomb_obs_grid`(other boxes)，**不依赖 player**。

### 2.4 缓存键含 player（4140/4218/4262 三层绑定）

---

## 3. 第 1 轮判定

### 3.1 B1'' 的可行性分析

**核心洞察（来自 5803）**：A* 的**推箱骨架**（箱的轨迹、每次 push 的可行性）**只取决于箱布局 + 墙**，
因为每次 push 后玩家位置被强制设为箱旧位置。**唯一依赖 player 精确坐标的是"第一次 push 前的初始 walk"**。

**推论**：若把"初始 walk"从 A* 骨架中分离，则骨架可按 `(box, target, other_boxes)` 缓存——
这**正是 B1''**，且比上一轮认知更清晰：不是"分量降维"，而是"**分离初始 walk**"。

**具体等价性**：
- 对任意两个 player 起点 P1、P2，若它们经 BFS（障碍=other_boxes+box）都属于**同一可达分量**，
  则"P1 能否达到任意 push 位" == "P2 能否达到任意 push 位"。
- 因此首次 push 的可行性（各方向 push 位是否可达）在分量粒度上与 P1/P2 无关。
- 首次 push 之后，玩家位置完全由箱轨迹决定（5803），与 P1/P2 无关。

**→ B1'' 在理论上成立：箱可达性（含首次 push 可行性）在"player 可达分量"粒度与 P1/P2 解耦。**

**主要障碍（工程成本）**：
1. **初始 walk 的精确路径**：`g_subtask_p_path_buf` 依赖 `player_parent_code`（BFS 树），
   不同 P1/P2 即使在同分量，最短路径也不同。若缓存骨架但重算初始 walk，需在 A* 里把"首次 walk"与"push 骨架"解耦。
2. **visit 表索引**：`subtask_visit_table[box][player]`(4996-4998) 现在按精确 player 索引。
   若改成分量 id，需把索引从精确坐标换成分量 id，或只对"首次 push 前"用分量 id。
3. **初始 walk 的代价**：`walk_grid_steps`(5669) 依赖 `player_dist_code`(BFS 距离)，不同 P1/P2 距离不同。
   骨架缓存只能复用"可行性"，不能复用"精确 walk 代价"——需重算首次 walk 代价。

**结论**：B1'' **理论可行**（5803 提供坚实依据），但**工程成本高**（需改 A* 首次 walk 分离 + visit 表 / parent 重建），
且**收益有限**（每个 subproblem 只省一次"首次 push 前的 walk"，而该 walk 通常很短，A* 主搜索才是大头）。

### 3.2 B1' 的可行性分析

**代码事实**：
- `s_compare_box_route_costs` 默认 false（3812），仅 Semantic 的 `rebuild_verified_semantic_mapping` 临时开启（10032）。
- 因此 legacy/vehicle 双跑（4011-4022）是 **Semantic-only**，且要求 `active_box_count==1`。
- Classic 主路径（`classic_compute_real_cost`）直接用 `solve_subtask_by_pos_with_inactive_retry`，无双跑。

**推论**：
- B1' 扩容在 **Classic 主路径**的收益 = 减少环形 evict 挤掉"同 player 轮内重复调用"。
  但 Classic 每轮 cost 矩阵对每个 (box,target) 通常只调一次 `solve_subtask_by_pos`，
  **轮内重复极罕见**（除非 joint 递归同态）。
- joint 递归（`classic_evaluate_joint_sequence`）里会多次调 `solve_subtask_by_pos`，但**每次 player 已变**（临时改 player），
  走不同键 → B1' 对 joint 收益也有限。
- **B1' 的真实收益很低**：Classic 主路径缺乏"同 player、同 (box,target)"的重复调用。

**结论**：B1' **可行但收益低**，与"只改善轮内/同态命中"的既有判断一致，且**在 Classic 上比预想更低**
（因为双跑是 Semantic-only + active_box_count==1 门控）。

---

## 4. 对主方案的影响

- B1'' 的**理论可行性**被 5803 强化（推箱骨架与 player 解耦），但**工程成本高、收益有限**，仍列为远期。
- B1' 的**收益需下调**：Classic 主路径重复调用少，扩容价值低。
- **不改变 P0-A / C1 的结论**。

---

## 5. 待审判问题（交给独立 agent 第 2 轮）

1. 行 5803 `next_node.p_pos = curr.b_pos;` 是否确实使"首次 push 之后的玩家位置与初始 player 无关"？
   有没有其他写 `p_pos` 的地方（如多段 walk）破坏这一性质？
2. "首次 push 前 player 需 walk 到 push 位"的 walk 是否真的只依赖"可达性"而非"精确路径"？
   即：同分量内不同起点，首次 push 的**可行性**是否相同？**代价**呢？
3. B1'' 若只缓存"推箱骨架"、重算"首次 walk"，是否不降质？首次 walk 重算的成本是否显著？
4. B1' 在 Classic 主路径的收益是否真的低？（是否有我漏掉的同 player 重复调用场景）
5. B1'' 的 visit 表从 `[box][player]` 改 `[box][comp]` 是否可行？代价多大？
6. 有没有更简单的、能抓住"跨 player 复用首次 push 可行性"的折中方案（不重构 visit 表）？
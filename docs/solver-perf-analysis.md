# Solver 计算量分析 (2026-06-15, 修订版)

> **修订说明**: 2026-06-15 18:30 核对原报告, 发现 §1 数据有 3 处失真, §2 收益估算偏高. 修订版直接内嵌核对结论 (用 `> 核对:` 块标出), 补全原报告漏算的 4 处大量 solve_subtask 调用, 加上"先预处理空地图连通区域" 4 层优化思路讨论.
>
> 来源: 原报告 commit 7e39533 + 核对分析 (AGENTS.md / MEMORY.md 记录).

---

## 0. TL;DR

报告框架**方向对** (V 表共享 / chain 评估剪枝 / TOPK 调参是三个真优化点), 但 **§1 数据估算有 3 处失真**, 后续"5M -> 1.5M" ROI 数字**虚高**.

**真实 cell 访问量大概比原报告低估 1.5-2x**, "省 70%" **乐观估**;实际收益要乘 0.5-0.7 系数, 但**绝对方向仍然有效** (P0 + P1 仍能省 50-65% cell 访问).

**"先预处理空地图连通区域" 思路** (§3.2) 跟方向 3/4 组合, 预期省 50-65% cell 访问, 全部不破坏路径质量.

---

## 1. 当前算法结构

### 1.1 核心数据结构

- **状态空间**: `(box_pos, player_pos) = 12×16×12×16 = 36864 个状态`
- **V 表**: `subtask_best_g_table[12][16][12][16]` (cpp:3325-3330) + `subtask_seen_table[12][16][12][16]` (cpp:3325-3327)
- **V 表大小**: 2 × 12×16×12×16 × 2B = **144 KiB (0.14 MB)**, 远小于 4MB.
- **V 表语义**: 跨 A* run 用 `subtask_visited_version` 隔离 (cpp:3331-3339)

> **核对 1.1**: 原报告"V 表 4MB" **失真 ~28x**, 实际 144 KiB. 后果: 方向 3 "V 表跨 run 共享" 内存代价**几乎为 0**, 比原报告估的还宽松.

### 1.2 1 次 solve_subtask 计算量

- 状态访问 **~30 iters (中位 14)**, 不是 ~120.
- 每状态展开 4 push 方向
- 每方向: 边界/wall/box 检查 + **mini BFS for player_reachable** (4 push 方向**共享 1 次 BFS 算的 player_dist 表**)
- 1 次 solve_subtask ~30 × 192 (12×16 BFS) = **~6K cell 访问** (不含常数项 wall/box/mob_at 检查)

> **核对 1.2**: 原报告"iters=54-72 (平均 ~120)" **严重失真**.
>
> 实测统计 (`debug3.log` 38 个 Subtask OK iters):
>
> | iters | 次数 | 占比 |
> |-------|-----|------|
> | 6     | 7   | 18%  |
> | 7-8   | 2   | 5%   |
> | 12-15 | 12  | 32%  |
> | **54-57** | **15** | **39%** |
> | 72    | 1   | 3%   |
>
> - 平均 iters = **30.7** (不是 120)
> - 中位数 = 14 (大量小 iters)
> - 最大 = 72 (原报告抽样值)
>
> 原报告"~92K cell 访问" **失真 ~15x**; 实际 ~6K. 注: bomb task iters 通常 2-6 (~1K cell).

### 1.3 完整 solve 计算量 (修订)

> **核对 1.3**: 原报告"5M cell 访问" **失真 2-3x** 且**漏算 4 处大量 solve_subtask 调用**.

原报告算了 (基于错误 92K 单次 cost):
- PHASE2-BEAM 选 box: 3 × 92K = 280K
- Chain 评估: 5 × 92K = 460K
- try_chain_bomb_unlock (per box): 5 × 92K = 460K
- Chain bomb execute: 5 × 92K = 460K
- 累计 ~1.6M / box, 3 box 总 ~5M

原报告**漏算 4 处**:
1. **chain bomb 死锁检查 (line 8096-8101)**: 每次执行 chain TASK_BOMB 之前, 对所有 pending box 各跑 1 次 `solve_subtask` 判死锁. 累计 20-30 次/Phase2.
2. **chain proactive scan (line 8201-8219)**: 每个 pending box 跑 1 次 `solve_subtask` 判 A* 失败, 才进 try_chain_bomb_unlock. 累计 10-20 次/Phase2.
3. **evaluate_tasks 内 before_ok (line 3056)** + **after_ok (line 3079)**: 每 pending box 1 次 + 每 candidate_wall 1 次, 累计 18-54 次/Phase2.
4. **classic_solve_greedy cost 矩阵 (line 9994-10270)**: classic 路径每次重建 cost 矩阵是 N×N + 重算 + lookahead, 累计 30-50 次/task.

**修订后完整 solve cell 访问估算** (per task):

| 来源 | 次数 | 单次 | cell 访问 |
|------|-----|-----|-----------|
| PHASE2-BEAM 选 box | 3-9 | 6K | 18-54K |
| chain 死锁检查 (8096) | 20-30 | 6K | 120-180K |
| chain proactive scan (8201) | 10-20 | 6K | 60-120K |
| evaluate_tasks before_ok | 3-9 | 6K | 18-54K |
| evaluate_tasks after_ok | 15-45 | 1K (bomb task) | 15-45K |
| chain 评估内部 (eval_chain) | 5-10 | 6K | 30-60K |
| try_chain bomb_can_reach_wall | 5-20 | 1K | 5-20K |
| classic 路径 cost 矩阵 | 30-50 | 6K | 180-300K |
| **总和 per task** | | | **~450-800K** |

3 box 累加 + 多次 re-eval (obstacles 变) = **1.5-3M cell 访问 per task** (原报告估 5M, 实际 1.5-3M).

> debug3.log 38 个 iters = 1167, 平均 30.7, 跟上面"~6K/次" 估算内部一致.

---

## 2. 优化方向 (修订)

### 2.1 方向 1: 状态空间分解 (数学最优, 工程代价高)

**观察**: valid (box, player) 配对数 ~100-200, 不是 36864.
- 50-70 inner cell (12×16 减去 1 圈外墙 + inner_wall)
- 乘以"4 邻 push 方向平均 2-3 个不靠墙" = 100-210 配对

> **核对 2.1**: 原报告"~800 配对" **高估 4-8x**, 但量级 O(100) 一致, 优化方向结论不变.

**实现**: A* 展开时查 valid 配对表, 不合法配对 skip.

**数学收益**: A* expand 提速 ~46x (理论上界), 实际受 V 表访问数限制 ~2-3x.

**代价**: 静态预计算表, box 移动要重算 (高频), 工程代价大.

**结论**: **理论最优但实现复杂, 性价比低, 不优先做**.

### 2.2 方向 2: mini BFS 跨 run 缓存 (实施部分, 仍有空间)

**当前**: A* expand 1 次跑 1 次 multi-source BFS 算 player_dist, 4 push 方向共享.
**已优化**, 见 cpp:3409-3446.

**剩余空间**: 多次 solve_subtask 跨 run 共享 player_dist?
- **不实用**: solve_subtask 之间 obstacles (other_boxes) 变化, player_dist 表失效.
- **例外**: 同一 obstacles 下的多次 solve_subtask 可共享 (跟方向 3 合并).

### 2.3 方向 3: V 表跨 A* run 共享 (ROI 高, P0)

**观察**: `subtask_best_g_table` 当前是 per-A* 私有 (`subtask_visited_version` 隔离).

**PHASE2-BEAM 选 box 时, 3 个 A* obstacles 完全相同** — V 表可以共享.

**实现**:
- PHASE2-BEAM 入口 memset V 表 0xFF
- 3 个 A* 用同一张 V 表
- 后续 A* expand 先查 V, 命中且 g 不优则 skip

**数学收益**:
- 3 A* 共享 1 张 V: **省 20-40% cell 访问** (原报告估 30-55%, 偏高; bomb task iters 小, 共享 V 收益小)
- 1.5-3M cell 访问 → **~1-2M**

**代价**:
- V 表内存增量 **0** (已分配 144 KiB, 跨 run 共享不增加)
- 跨 PHASE2 iteration obstacles 变要清零 (用 `subtask_obstacles_version` 计数 + V 表 entry 带 version tag)

**结论**: **ROI 高**, 跟现有 `subtask_visited_version` 机制兼容, 改 ~50 行. **建议 P0**.

### 2.4 方向 4: chain 评估剪枝 (ROI 高, P0)

**当前**: `eval_chain_for_box` 调 N 处 `bomb_can_reach_wall` × `solve_subtask_by_pos` (实测 wall_cands 邻 5 步, depth=1 评估 5-15 次, depth=2 评估 ≤ 6 次).

**实现**:
- `eval_chain_for_box` 入口 memset V 表
- 多次 `solve_subtask_by_pos` 共享 V 表

**数学收益**:
- 单 chain 评估: **省 20-35%** (原报告估 30-50%, 偏高; wall_cands 已经过 v2.1 限制到 ~10-15 个, 评估次数没有原报告估的那么高)
- 全 PHASE2: 1.5-3M → **~1-1.8M**

**结论**: **ROI 高, 跟方向 3 一起做** (共用 V 表, 链式复用). **建议 P0**.

### 2.5 方向 5: PHASE2-BEAM TOPK 缩减 (低风险, P0)

**当前**: `PHASE2_BEAM_TOPK = 3` (h:215, 使用点 cpp:4934 — 原报告混淆了声明点和调用点).

**可调**: TOPK=2 节省 1/3, 但可能漏最优 box.

**风险**: 某些 map top 2 box 不是全局最优, 漏选会退化.

> **核对 2.5**: 原报告"省 33%" **乐观**; 真实 **20-25%** (因为 select_phase2_box_task 还调了 score_subtask_result + estimate_remaining_assignment_cost, 不只是 solve_subtask).

**结论**: **低风险但需现场 A/B 测试, 改 1 行 (常量值)**. **建议 P0** (但**单独 1 个 commit**, 现场 8 map 验证, 任何 1 个 map path 变 → 立即回滚).

### 2.6 原报告没提的优化点 (补 3 个, 全部 P1)

#### 2.6.1 chain 死锁检查缓存 (line 8096-8101 + 8201-8219)

每轮 Phase2 主循环跑 N 次 solve_subtask 判 deadlocked box, obstacles 完全一样, 跟方向 3 一样可以共享 V 表.
- **估算**: 省 50K-100K cell 访问, 改动 ~10 行.
- **建议 P1** (跟方向 3 一起做).

#### 2.6.2 evaluate_tasks 内 candidate_wall 评估 (line 3055-3107)

每轮 evaluate_tasks 跑 1 次 `before_ok` + N 次 `after_ok`, 都在同 obstacles 下.
- **估算**: 省 10K-30K cell 访问, 改动 ~10 行 (套 V 表).
- **建议 P1**.

#### 2.6.3 is_box_deadlocked_for_target 触发的常数项检查

每 iter A* 展开 4 方向都调一次, 调 is_wall 4 次 + is_occupied 2 次. 是 O(1) 检查, 乘以 iters 30-120 = 120-480 次/call.
- **微优化空间**: 用 cached 邻位结果. 收益 < 5%, **不建议**.

---

## 3. "先预处理空地图连通区域" 优化思路 (新增, 4 层)

> 思路核心: 启动时 (或 dry_run 入口) 对**去掉 box/bomb/bomb-wall 的空地图** 跑 1 次 flood fill, 提取静态结构 (可达位 / CC / gate / mini sokoban), 跟 box/bomb 动态 obstacles 解耦. 后续 A* 调用前用静态结构做剪枝, 不破坏路径质量 (因为静态结构反映"玩家 / box 永远走不到的"部分).

### 3.1 思路 1: 静态"可达位" mask (浅, 改动小)

**做法**: Solver 启动时跑 1 次"玩家可达位" flood fill, 把外墙 + inner_wall 当障碍, 得 `player_reachable_mask[12][16]`. box 死锁推位 `is_wall && !player_reachable_mask` 可以直接判死锁.

**收益**:
- 减少 is_box_deadlocked_for_target 误判 (它只看 box 邻 4 wall, 不看 player 能否到)
- 减少 mob_at 误判 (push_from 在不可达位 → 实际推不到)
- **估算**: 省 10-20% cell 访问, 改动 ~30 行 (1 次 BFS + A* 展开时查 mask)

**风险**: low. 只读不改.

**正确性**: 数学正确. 可达位定义是"在仅 inner_wall 作障碍时玩家可到" — 跟 box/bomb 无关, 是 upper bound (因为有 box/bomb 时可达位只可能更小).

### 3.2 思路 2: 区域连通分量 (CC) + box-target 区域归类 (中, **P1 推荐**)

**做法**: 同上求 `player_reachable_mask`, 但额外做"4 邻 inner cell 的连通分量" CC 编号 `cc_id[12][16]`. 然后:
- 每个 box 找 `cc_id[box_pos]`
- 每个 target 找 `cc_id[target_pos]`
- box-target cost 矩阵中, **不同 cc 的 box-target pair cost 直接 = INF** (不可达, 不用跑 solve_subtask)

**收益**:
- 消除"跨 cc 的死配对", 减少 solve_subtask 调用次数
- 12×16 地图通常 1-4 个 cc (有 inner_wall 分割时多)
- **估算**: 省 15-30% cell 访问 (消灭 30-50% 死配对), 改动 ~50 行 (CC 编号 + cost 矩阵前过滤)

**风险**: low. cc_id 是基于 inner_wall (静态), 跟 box/bomb 移动无关. bomb 炸 wall 会改 inner_wall, 所以**每炸 1 颗 bomb 要重算 cc_id** (4 邻 BFS O(192)).

**正确性**: 跨 cc box-target 确实不可达 (因为玩家也走不到). 即使 box 推到 cc 边界, 玩家到不了 push_from. **数学正确, 不破坏路径质量**.

### 3.3 思路 3: 区域间"必经门" 索引 (深)

**做法**: cc 之间用 inner_wall 段作为"必经门" (地图上通常 1-2 cell). 记录 `cc_gate[cc1][cc2] = (r, c)`. box 跨 cc 移动必须先炸这个 gate.

**收益**:
- chain bomb 评估时, 直接用 cc_gate 当 wall 候选, 不必 BFS 邻 5 步搜 wall
- buffer unblock 时, 找跨 cc 的 buffer 位时 O(1) 查 cc_gate
- **估算**: chain 评估内部从 5-10 处 × solve_subtask 缩到 1-2 处, 省 30-50% chain 计算

**风险**: medium. cc_gate 需要"minimal" 性质 (走完 cc 内所有 cell 必须经过的门). 算错会漏掉真路径.

**正确性**: cc_gate 是 box 跨 cc 的**必要条件**, 不是充分条件. 评估**不破坏**正确性 (反而能早期 reject 错配).

### 3.4 思路 4: "内层" mini sokoban 提取 (深, 改动大)

**做法**: 对每个 cc, 提取"该 cc 内 box 推到 target 的所有合法 push 序列" = 一个 mini sokoban 实例. 求解 mini 实例 = 直接 BFS/IDA*, 不调 solve_subtask.

**收益**:
- 同 cc 内 box-target 配对, 把"通用 A* on full 12×16 状态空间" 缩成 "mini A* on k×j 子图"
- mini 状态空间通常 k×j=20-40 cell, push 序列 5-15 步, 状态 ~100-500
- **估算**: 同 cc 内 solve_subtask 提速 5-10x, 全局省 30-50% cell 访问

**风险**: high. mini 实例提取要小心:
- cc 是 4 邻 cell, box 4 邻 push 需要"对侧空" — 推位可能在 cc 边界
- 玩家可达性在 mini 内隐含 (cc 内 cell 玩家都能到), 但 push_from 需要 box 的"对侧" cell 也在 cc 内
- bomb/box 障碍在 mini 内是动态的, mini 实例每轮 Phase2 要重算

**改动**: 大 (200-500 行), 实施 1-2 周.

**正确性**: **数学正确的前提是 mini 实例提取忠实** — mini 不能漏掉任何"非 cc 内" 的 push (理论上 push 总在 cc 内, 因为 box 永远在 cc 内, push 不会出 cc). 但**box 被推到 cc 边界 cell 时**, push 方向可能从 cc 内推出去 (此时 box 出 cc). mini 实例要保留"出 cc 的 push" 作为退路.

### 3.5 综合建议: 思路 2 + 思路 3 组合 (最优 ROI)

| 思路 | 收益 | 改动 | 风险 | 建议 |
|------|-----|------|-----|------|
| 3.1 可达位 mask | 10-20% | 30 行 | low | 可选 P2 |
| **3.2 CC 编号 + 配对过滤** | **15-30%** | **50 行** | **low** | **建议 P1** |
| 3.3 cc_gate 索引 | 30-50% chain | 80 行 | medium | P2 |
| 3.4 mini sokoban | 30-50% 全局 | 200-500 行 | high | P3 |

### 3.6 怎么不影响现有路径质量 (论证)

- **方向 3 (V 共享)**: V 表存的是 "已访问状态的 best g", 跟路径质量无关. 共享 V 表只是说"另一个 A* 已经算过这个状态了, 不要重算" — 跟原算法等价.
- **方向 4 (chain V 共享)**: 同上.
- **方向 5 (TOPK=2)**: 唯一可能"漏选最优 box" 的, **必须现场刷板 8 map 验证不退化**. 任何 1 个 map 退化, TOPK=2 立即回滚.
- **思路 3.2 (CC 过滤)**: 配对 cost=INF 是数学正确的 (跨 cc 物理不可达). 跟原算法等价 (原算法会跑 solve_subtask 然后返回 INF, CC 过滤直接给 INF, 行为一致).

**底线**: 任何优化都要加**回归测试** — 跑 8 map 验证 path 跟优化前 byte-by-byte 一致. 有 1 个 map 不一致, 立即回滚.

---

## 4. 推荐实施顺序 (修订)

| 优先级 | 改动 | 期望 cell 访问省 | 风险 | 改动量 | 验证 |
|--------|------|------------------|------|--------|------|
| **P0** | 方向 5 TOPK=2 (h:215 改 1 行) | 20-25% | low | 1 行 | 现场 8 map 刷板, path 对比 |
| **P0** | 方向 3 V 表跨 A* 共享 | 20-40% | medium | ~50 行 | 单元 + 集成 |
| **P0** | 方向 4 chain V 共享 | 20-35% | medium | ~30 行 | 单元 + 集成 |
| **P1** | 思路 3.2 CC 配对过滤 | 15-30% | low | ~50 行 | 单元 + 集成 |
| P1 | 2.6.1 chain 死锁检查缓存 | 10-20% | low | ~10 行 | 单元 |
| P1 | 2.6.2 evaluate_tasks 共享 V | 5-15% | low | ~10 行 | 单元 |
| P2 | 思路 3.1 可达位 mask | 10-20% | low | ~30 行 | 单元 |
| P2 | 思路 3.3 cc_gate 索引 | 30-50% chain | medium | ~80 行 | 集成 + 现场 |
| P3 | 思路 3.4 mini sokoban | 30-50% 全局 | high | 200-500 行 | 集成 + 现场 |

**P0 + P1 组合预期**:
- 原报告估"省 70%" — **真实估 50-65%** (原报告高估 ~10%)
- 5ms/ISR 假设下, 当前 ~50ms per solve, 优化后 ~20ms, 省 30ms per box
- 3 box 总省 ~90ms per task, 总比赛时间 9.155s 节省 **~1%**
- **物理动作 5ms × 1000 步 = 5s 中省 90ms = ~1.8%** (原报告说 2%, 接近)

**真实瓶颈不在求解器** (solver 50ms vs 物理动作 5s, solver 只占 1%), 优化求解器**对总时间贡献 < 2%**.
**但**: 求解器优化让**思考时间更稳**, 减少 timeout / stuck 概率, 间接避免重跑 (重跑 = 30s+ 罚时).

---

## 5. 验证方法 (修订)

跟原报告 §4 一致, 但加 3 个细节:

1. **回归测试 byte-by-byte**:
   - 跑 8 map × 3 box, 对比优化前后 `sdbg_plan_dump` 输出 (action 序列)
   - 有 1 个不一致 → 立即回滚
   - 加自动对比脚本 (agent 写, 用户刷板拿 log)

2. **真实 timing 测试**:
   - 现场刷板, 抓 solver 端到端时间 (从 "Planning..." 到 last action enqueue)
   - 改前 vs 改后同 workload, 平均时间差
   - 时间差 < 5% → 优化"白做" (被 noise 淹没), 改回去

3. **Stuck 率测试**:
   - 跑 8 map × 多次, 统计 phase2_stuck 触发次数
   - 优化不应该让 stuck 率上升 (上升 = 路径质量退化)

---

## 6. 风险评估 (修订)

跟原报告 §5 一致, 加:

- **CC 配对过滤 (思路 3.2)**: 唯一风险是 cc_id 算错 (漏 cell 进 cc). **建议加单元测试** — 9 张标准 map, 算 cc_id, 对照手算.
- **V 表跨 A* 共享**: 原报告说"obstacles 变要清 V" — **加 `subtask_obstacles_version` 计数**, obstacles 变 (box/bomb/wall 移动) 递增, V 表 entry 带 version tag, 不匹配视为未访问.
- **TOPK 调参**: 单独 commit, 现场 8 map 刷板, **任何 1 个 map path 变 → 立即回滚 + 标 `❗EXCEPTION❗`**.
- **chain V 共享 (方向 4)**: chain 评估内部多次 `solve_subtask_by_pos` obstacles 是否完全一致需严格验证 — 每次 `try_walls` 会**临时改 grid wall** (line 2731, 2746) + **改 bombs[]** (line 2750), restore 时还原. 所以"obstacles 完全一致" 的前提是 `try_walls` 的 restore 正确, 跟 chain V 共享正交 — **风险可控, 但要加单测验证**.

---

## 7. 不在范围 (沿用原报告 §6, 微调)

- A* 启发式 h 函数优化: GOAL_H * PLAN_COST_PUSH_STEP 当前是 box 离 target 距离, 已是 admissible heuristic, 优化空间小
- Open list 数据结构优化: 当前是 vector linear scan (O(n) min), 改 heap O(log n) 收益小 (n~30, 不是 120 — 跟原报告 1.2 失真一致)
- Iterative Deepening A*: 不适合本问题 (box 必须最终到 target, 不是 cost-bound search)
- 求解器并行 (多线程): 平台 RT1064 单核 RT-Thread, 不可行
- GPU/硬件加速: 平台不支持

---

## 8. 总结

原报告**框架对, 数据失真**. 真实 cell 访问量比原报告低估 ~1.5-2x, 但绝对量级一致 (M 级).

**最优路径**: P0 (方向 3/4/5) + 思路 3.2 (CC 配对过滤) 组合, 预期省 50-65% cell 访问, 全部不破坏路径质量.

**最关键 1 个改进**: 写**回归测试脚本** (8 map × 3 box, action 序列对比). 任何优化 commit 前先跑 baseline, 改完跑对比, 不一致立即回滚.

**真实瓶颈**: solver 不是主瓶颈, 物理动作才是. solver 优化对总比赛时间贡献 **< 2%**. **价值在稳定性** (减少 stuck/timeout) 而非绝对速度.

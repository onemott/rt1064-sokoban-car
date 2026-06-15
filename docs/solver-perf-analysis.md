# Solver 计算量分析 (2026-06-15)

## 1. 当前算法结构

### 1.1 核心数据结构

- **状态空间**: `(box_pos, player_pos) = 12×16×12×16 = 36864 个状态`
- **V 表**: `subtask_best_g_table[12][16][12][16]` = 4MB (cpp:3325-3330)
- **V 表语义**: 跨 A* run 用 `subtask_visited_version` 隔离 (cpp:3331-3339)

### 1.2 1 次 solve_subtask 计算量

- 状态访问 ~120 (debug3.log iters=54-72)
- 每状态展开 4 push 方向
- 每方向: 边界/wall/box 检查 + **mini BFS for player_reachable**
- 1 次 solve_subtask ~120 × 4 × 192 (12×16 BFS) = **~92K cell 访问**

注意: 4 push 方向**共享 1 次 BFS 算的 player_dist 表** (cpp:3409-3446, 已优化, 注释 L3580-3582 明确说)

### 1.3 完整 solve 计算量

| 阶段 | 次数 | 单次 cost | 累计 |
|------|------|----------|------|
| PHASE2-BEAM 选 box | 3 box × 1 solve_subtask | 92K | 280K |
| Chain 评估 eval_chain_for_box | 5 bomb_can_reach_wall × 1 solve_subtask | 92K | 460K |
| try_chain_bomb_unlock (per box) | 5 处 chain × 1 solve_subtask | 92K | 460K |
| Chain bomb execute | 5 solve_subtask | 92K | 460K |
| **单 box 总** | | | **~1.6M cell 访问** |
| **3 box 总** | | | **~5M cell 访问** |

debug3.log 实测 iters=54-72 per subtask, 跟估算一致.

## 2. 优化方向 (数学可能性)

### 2.1 方向 1: 状态空间分解 (数学最优, 工程代价高)

**观察**: valid (box, player) 配对数 ~ 800 (粗估), 不是 36864.
- 80 cell 可达 box 位置 × ~10 个 push 邻位 = 800

**实现**: A* 展开时查 valid 配对表, 不合法配对 skip.

**数学收益**: A* expand 提速 ~46x (但实际访问状态数跟 V 表相关, 实际加速 ~5-10x)

**代价**: 静态预计算表, box 移动要重算 (高频), 工程代价大.

**结论**: 理论最优但实现复杂, 性价比低.

### 2.2 方向 2: mini BFS 缓存 (实施部分, 仍有空间)

**当前**: A* expand 1 次跑 1 次 multi-source BFS 算 player_dist, 4 push 方向共享.
**已优化**, 见 cpp:3409-3446 注释 "等价新方案: 1 个 bfs_path 共享 4 push 方向".

**剩余空间**: 多次 solve_subtask 跨 run 共享 player_dist?
- **不实用**: solve_subtask 之间 obstacles (other_boxes) 变化, player_dist 表失效.

### 2.3 方向 3: V 表跨 A* run 共享 (数学最优, 实现中等)

**观察**: `subtask_best_g_table[12][16][12][16]` 当前是 per-A* 私有 (`subtask_visited_version` 隔离).

**PHASE2-BEAM 选 box 时, 3 个 A* obstacles 完全相同** — V 表可以共享.

**实现**:
- PHASE2-BEAM 入口 memset V 表 0xFF
- 3 个 A* 用同一张 V 表
- 后续 A* expand 先查 V, 命中且 g 不优则 skip

**数学收益**:
- 3 A* 共享 1 张 V: 节省 55% (3 A* 总访问 ~160 vs 当前 360)
- 5M cell 访问 -> ~2.3M

**代价**: V 表 4MB 内存, 跨 PHASE2 iteration obstacles 变要清零.

**结论**: ROI 高, 跟现有 `subtask_visited_version` 机制兼容, 改 ~50 行.

### 2.4 方向 4: chain 评估剪枝 (最高 ROI)

**当前**: `eval_chain_for_box` 调 5 处 `bomb_can_reach_wall` × `solve_subtask_by_pos`.
- 5 次 A* obstacles 几乎相同 (只有 box 起点不同)
- 1 A* full run + 4 A* 走 V 表捷径 = 节省 60-80%

**数学收益**:
- 单 chain 评估: 5 A* 460K -> ~150K, 节省 67%
- 全 PHASE2: 5M -> ~2.5M

**实现**:
- `eval_chain_for_box` 入口 memset V 表
- 5 处 `solve_subtask_by_pos` 共享 V 表

**结论**: ROI 最高, 跟方向 3 一起做.

### 2.5 方向 5: PHASE2-BEAM TOPK 缩减 (低风险)

**当前**: `PHASE2_BEAM_TOPK = 3` (cpp:215), 3 box 跑 3 A*.
**可调**: TOPK=2 节省 1/3, 但可能漏最优 box.

**风险**: 某些 map top 2 box 不是全局最优, 漏选会退化.

**结论**: 低风险但需要 A/B 测试, 改 1 行 (常量值).

## 3. 推荐实施顺序

| 优先级 | 方向 | 期望收益 | 风险 | 改动量 |
|--------|------|---------|------|--------|
| **P0** | 2.5 TOPK 调参 | 33% | 低 | 1 行 |
| **P0** | 2.3 V 表跨 A* 共享 | 30-55% | 中 | ~50 行 |
| **P1** | 2.4 chain 评估共享 V | 30-50% | 中 | ~30 行 |
| P2 | 2.1 状态空间分解 | 50%+ | 高 | 大 |

**P0 + P1 组合预期**: solve_subtask 总计算量从 5M -> ~1.5M cell 访问, **节省 70%**。
**5ms/ISR 假设**: 当前 ~50ms per solve, 优化后 ~15ms, **省 35ms per box**。
**3 box 总省 ~100ms per task**, 总比赛时间 9.155s 节省 ~1%, **物理动作 5ms × 1000 步 = 5s 中省 100ms = 2%**。

## 4. 验证方法

- 加 `SDBG_SOLVE_PERF=1` debug 开关, 每次 A* 报告 iters / max_open / cell_visited
- 改前 baseline: 跑 8 个 map × 3 box = 24 次 solve, 平均 cell_visited
- 改后对比: 同 workload, 验证 cell_visited 减少比例
- 验证不破坏正确性: 跑 8 个 map 看 box 路径是否跟改前一致

## 5. 风险评估

- **V 表跨 A* 共享**: 内存增加 0 (已分配 4MB), 逻辑改动需小心
  - obstacles 变化时必须清零 V
  - bomb / 其他 box 位置变化都算 obstacles 变化
- **chain 评估共享 V**: 同上, chain 评估内部 5 次 A* obstacles 是否完全一致需严格验证
- **TOPK 调参**: 现场刷板 8 map 验证不退化

## 6. 不在范围

- A* 启发式 h 函数优化: GOAL_H * PLAN_COST_PUSH_STEP 当前是 box 离 target 距离, 已是 admissible heuristic, 优化空间小
- Open list 数据结构优化: 当前是 vector linear scan (O(n) min), 改 heap O(log n) 收益小 (n~120, log n 跟 n 差 ~7x, 但常数项差距)
- Iterative Deepening A*: 不适合本问题 (box 必须最终到 target, 不是 cost-bound search)

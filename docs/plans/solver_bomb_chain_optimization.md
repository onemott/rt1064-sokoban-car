# 求解器 Bomb 链式解锁数学优化方案

> **状态**: 方案讨论 (数学设计阶段, 不动代码)
> **基础证明**: [`map_3_solution_proof.md`](../map_3_solution_proof.md) (物理可解性) + [`map_3_solver_proof.md`](../map_3_solver_proof.md) (当前算法必然 ABORT)

---

## 0. 问题形式化

### 0.1 已知

从两份证明中提取的数学事实:

1. **Wall 分类** (map_3 揭示的通用模式):
   - **Path wall**: 在 box→target A\* 穿墙路径上 (Layer 2 可见)
   - **Box-neighbor wall**: 在 box 5 步 BFS 邻域内 (Layer 3 可见)
   - **Bomb-neighbor wall**: 在 bomb 4 步邻域内 (Layer 1 可见)
   - **Player passage wall**: 不在上述三类, 但堵死 player 到达 bomb 推位置的必经通道 (所有层都不可见 → **结构性盲区**)

2. **Chain dependency**: W\* = {w₁, w₂, ..., wₖ} 需 sequential 炸, 即 blast(wᵢ) 后才能 bomb_can_reach_wall(wᵢ₊₁).

3. **Current algorithm failure mode** (solver_proof Lemma 1-5):
   - Layer 2/3 看不到 player passage wall
   - Layer 1 看到但只评估 k=1 (单发不足)
   - 贪心执行浪费关键 bomb → 后续永久不可达

### 0.2 目标

修改求解器使 `classic_solve_greedy()` 能处理 map_3 类 (多 critical wall + 顺序依赖), 同时:
- **不降低现有地图路径质量** (zero regression)
- **计算量可控** (RT1064 实时运行, <50ms overhead)
- **不引入新的 ABORT 路径**

---

## 1. 优化项 A: path_unblock 加可行性门控

### 数学动机

当前 Layer 2 找到第一个 bomb 可达的 wall 就立即 `execute_bomb_task`, 不评估炸后是否 feasible (solver_proof Lemma 4). 这导致 bomb (6,11) 在 iteration 1 被浪费于非关键墙 (3,11).

### 改动

`classic_try_path_bomb_unblock()` (semantic_solver_port.cpp:9176):

```
for each wall w in get_walls_in_path(astar_path_through_walls(box, target)):
  # 旧: execute_bomb_task(w) → success → return true
  # 新:
  1. Save state (grid, bombs[], player, bomb_count)
  2. 找到最近 bomb b 能推至 w (solve_subtask_by_pos)
  3. 模拟: grid[w]='-', 从 bombs[] 移除 b, 移动 player
  4. feasible = classic_assignment_has_finite_solution(boxes, targets)
  5. Restore state
  6. if feasible: execute_bomb_task(w) → return true
  7. else: continue to next wall
```

### 复杂度分析

- 每个 wall: 1 次 `solve_subtask_by_pos` (bomb→wall A\*) + 1 次 Hungarian (n≤3)
- wall 候选数: ≤10 (单条 path 上的墙)
- Hungarian O(n³) = O(27) per wall
- **总 overhead: < 1ms** (negligible)

### 零退化保证

- 旧行为: 炸第一面可推墙 → feasible 为 true 或 (未检查但碰巧有用)
- 新行为: 炸第一面**且 feasible** 的墙 → 至少和旧行为一样好
- 若所有 wall feasible=false → 退回 Layer 3 (跟旧行为一致)

### 对 map_3 的影响

不单独解决 map_3 (因为 feasible 仍为 false 对所有单墙), 但**防止浪费 bomb (6,11)**, 为后续优化保留关键资源.

---

## 2. 优化项 B: chain_unblock 扩展 wall 候选集

### 数学动机

solver_proof Lemma 1-2 证明了 (6,10) 对 Layer 2 (path) 和 Layer 3 (chain) 都不可见, 因为:
- 不在任何 box→target 穿墙路径上 (Lemma 1)
- 不在任何 stuck box 的 5 步 BFS 邻域 (Lemma 2)

但它**是** bomb (6,11) 的 1 步邻域 → Layer 1 可见. 当前 Layer 3 的 wall 候选集只有 box-neighbor walls, 缺失 player passage wall.

### 改动

`eval_chain_for_box()` (semantic_solver_port.cpp:2647) 的 wall 候选收集阶段:

**新增两个来源:**

```cpp
// 来源 1: bomb 3 步邻域墙 (捕获 player passage wall)
for (int b = 0; b < bomb_count; ++b) {
    // BFS from bomb position, radius 3
    for (int r = max(0, bp.x-3); r <= min(rows-1, bp.x+3); ++r) {
        for (int c = max(0, bp.y-3); c <= min(cols-1, bp.y+3); ++c) {
            if (heuristic(bp, point(r,c)) <= 3 && is_wall(r,c))
                add unique to wall_cands;
        }
    }
}

// 来源 2: box→free-target A* 穿墙路径墙 (捕获远距离 path wall)
//   "active target" 指未被 box 推到的 target, 代码里用 classic_target_occupied[t] 数组标记.
//   注: TargetEntry 结构没有 active 字段 (只有 BoxEntry 才有), 实际代码如下.
for (int t = 0; t < target_count; ++t) {
    if (classic_target_occupied[t]) continue;
    auto through_path = astar_path_through_walls(box_pos, targets[t].pos);
    auto walls = get_walls_in_path(through_path);
    for each wall w: add unique to wall_cands;
}
```

### 复杂度分析

- 来源 1: ≤4 bombs × ~25 cells × is_wall check → ~100 次 O(1) 检查. **~0.1ms**
- 来源 2: ≤3 targets × 1 A\* (穿墙) + wall 提取 → ~3 A\* × ~200 nodes. **~0.5ms**
- wall_cands 增长: 从 ~5-10 → ~15-25. 后续 depth 评估会受影响, 但见 §3 的截断策略.
- **总 overhead: < 1ms**

### 零退化保证

- 新增的 wall 不会改变旧 wall_cands 的顺序/存在性 → 旧候选全部保留
- depth 评估对新增 wall 尝试 → 若有用则找到新解; 若没用则 ignore (跟没加一样)
- **只在旧候选全 fail 时新增候选才可能产生不同的执行结果**

### 对 map_3 的影响

(6,10) 现在出现在 box C 的 chain_unblock wall 候选集中 (来自 bomb (6,11) 邻域). (1,10) 也出现 (来自 box C→t2 的 A\* 穿墙路径).

但单独这个优化不够 — 还需要 §3 的 sequential depth 评估 + §4 的 depth=3.

---

## 3. 优化项 C: chain_unblock — sequential depth=2 评估

### 数学动机

当前 depth=2 评估 (semantic_solver_port.cpp:2844-2860):

```cpp
for (w1, w2) in wall_cands[0..2] × wall_cands[0..2], w1≠w2:
    bomb_can_reach_wall(w1, initial_state)  // ← 在初始 state 检查
    bomb_can_reach_wall(w2, initial_state)  // ← 在初始 state 检查
    try_walls(2, [w1, w2])                  // ← 同时模拟炸两面
```

**缺陷**: 不支持 "先炸 w₁ 后 w₂ 才 reachable" 的链式依赖.
map_3 例: 先炸 (6,10) 后, player 才能走到西侧推 bomb (5,2) 炸 (4,2).

### 改动

将 depth=2 评估改为 sequential:

```cpp
// depth=2: sequential evaluation
for (int w1 = 0; w1 < d2_max; ++w1) {
    if (!bomb_can_reach_wall(wall_cands[w1], essential_bomb_mask))
        continue;
    
    // -- 模拟 blast w1 --
    save state;
    simulate_blast(wall_cands[w1]);  // grid, bombs, player
    
    for (int w2 = 0; w2 < d2_max; ++w2) {
        if (w1 == w2) continue;
        if (!bomb_can_reach_wall(wall_cands[w2], essential_bomb_mask))
            continue;  // ← 在 post-w1 state 检查!
        if (try_walls(2, [wall_cands[w1], wall_cands[w2]])) {
            best_depth = 2; best_walls = [w1, w2]; break;
        }
    }
    restore state;
}
```

### 注意: d2_max 需相应扩大

旧代码: `d2_max = min(3, wall_cands.size)` — 截断到 3.
新代码: 由于 wall_cands 扩大 (§2), `d2_max = min(5, wall_cands.size)` 以保证关键墙有机会被评估.

### 复杂度分析

- 旧: ≤ C(3,2) × 2 = 6 对, 每对 2 次 bomb_can_reach_wall (A\*) + 1 次 try_walls
- 新: ≤ 5 × 4 = 20 对, 每对 2 次 bomb_can_reach_wall + 1 次 try_walls, **但需 save/restore state per w1**
- w1 模拟次数: ≤5 (save/restore each)
- **最差: 5 state save/restore + 20 A\* + 20 try_walls → ~5ms**
- **典型: ~2-3 wall candidates pass bomb_can_reach_wall → ~0.5ms**

### 零退化保证

- Sequential check 是旧 simultaneous check 的超集: 若旧算法找到解 (w1, w2 在初始 state 都可达), 新算法也能找到 (因为 sequential 的第一步不改变 w2 的可达性)
- 执行仍只执行 chain_walls[0], 跟旧行为一致

### 对 map_3 的影响

chain_unblock 对 box C 的 depth=2 sequential:
- w1=(6,10): bomb_can_reach_wall ✓ → simulate blast (6,10)
  - w2=(4,2): bomb_can_reach_wall in post-blast state → player 现在可沿 r=6 走到西侧 → ✓
  - try_walls(2, [(6,10),(4,2)]): 炸两面后, box C 推 R 可到 (4,4), 但到 target 2 仍被 (1,10) 阻 → **失败**
  - 其他 w2 也不可行

→ depth=2 仍然不够, 需要 depth=3 (见 §4).

---

## 4. 优化项 D: chain_unblock — depth=3 评估

### 数学动机

map_3 box C 需要 (6,10) + (4,2) + (1,10) 三面 critical wall → depth=3.
当前代码 depth=3 被注释掉 (L2844: "实际 box 死锁通常 1-2 颗 bomb 解决, 3 颗不考虑").

### 改动

在 depth=2 之后添加 depth=3 sequential 评估:

```cpp
// depth=3: sequential evaluation (仅在 depth=2 全 fail 后)
if (best_depth == 0) {
    const int d3_max = 5;  // 与 d2_max 一致
    for (int w1 = 0; w1 < d3_max; ++w1) {
        if (!bomb_can_reach_wall(wall_cands[w1], essential_bomb_mask))
            continue;
        
        save state; simulate_blast(wall_cands[w1]);
        
        for (int w2 = 0; w2 < d3_max; ++w2) {
            if (w1 == w2) continue;
            if (!bomb_can_reach_wall(wall_cands[w2], essential_bomb_mask))
                continue;
            
            save state_l2; simulate_blast(wall_cands[w2]);
            
            for (int w3 = 0; w3 < d3_max; ++w3) {
                if (w1 == w3 || w2 == w3) continue;
                if (!bomb_can_reach_wall(wall_cands[w3], essential_bomb_mask))
                    continue;
                if (try_walls(3, [wall_cands[w1], w2, w3])) {
                    best_depth = 3; best_walls = [w1, w2, w3]; break;
                }
            }
            restore state_l2;
        }
        restore state;
    }
}
```

### 复杂度分析

- 最差: d3_max=5 → 5 × 4 × 3 = 60 组合, 每组合 1 次 try_walls
- State save/restore: ≤5 outer + ≤5×4 inner = 25 次
- **最差: ~15ms** (60 try_walls @ ~0.2ms each + 25 state ops)
- **典型: wall_cands 中 < 3 个通过 bomb_can_reach_wall → ~2ms**
- **实际: 只在 depth=2 全 fail 时激活 → 大多数地图不触发**

### 截断策略 (控制 worst case)

```
if (wall_cands.size > 8 || bomb_count < 3) → 直接跳 depth=3
```

即: depth=3 只在 wall 候选少且 bomb 充足时启用.

### 零退化保证

- depth=3 只在 depth=1 和 depth=2 都失败后才执行 → 不影响简单地图
- 与旧行为差异: 旧代码直接 return false; 新代码尝试 depth=3 → 可能找到新解

### 对 map_3 的影响

chain_unblock 对 box C, depth=3 sequential:
- w1=(6,10) ✓ → simulate → w2=(4,2) ✓ → simulate → w3=(1,10) ✓ → try_walls(3) → box C 全路径可达 ✓
- `eval_chain_for_box` 返回 chain=(6,10)→(4,2)→(1,10)
- `try_chain_bomb_unlock` 执行 chain[0]=(6,10), 返回 true

**后续迭代** (solver 主循环 continue 后):
- Iteration 2: box C chain_unblock → depth=2 sequential → (4,2)→(1,10) ✓ → execute (4,2)
- Iteration 3: box C chain_unblock → depth=1 → (1,10) ✓ → execute (1,10)
- Iteration 4: box C solvable → Hungarian + push
- Iteration 5: box B chain_unblock → depth=1 → (10,6) ✓ → execute → box B solvable → push

→ **SUCCESS** (follows the 93-step physical proof order).

---

## 5. 综合复杂度与集成顺序

### 5.1 各阶段计算开销汇总

| 优化 | 触发条件 | 最差 overhead | 典型 overhead | 大多数地图 |
|------|---------|-------------|-------------|-----------|
| **A** (path gate) | stuck boxes exist | < 1ms | < 1ms | ~0.5ms |
| **B** (expand wall_cands) | chain_unblock called | < 1ms | < 1ms | ~0.5ms |
| **C** (seq depth=2) | chain_unblock called | ~5ms | ~0.5ms | ~0.3ms |
| **D** (depth=3) | depth=2 全 fail + wall_cands ≤ 8 + bomb ≥ 3 | ~15ms | ~2ms | ~0ms (不触发) |

**总 overhead**: 普通地图 < 2ms; 复杂地图 ~20ms. RT1064 @ 600MHz 完全可承受.

### 5.2 推荐集成顺序

```
Step 1: A (path gate)         → 最小改动, 立即防止 bomb 浪费
Step 2: B (expand wall_cands)  → 基础设施, 不改执行逻辑
Step 3: C (seq depth=2)       → 激活链式评估
Step 4: D (depth=3)            → 处理 map_3 级复杂地图
```

每步可独立 commit 和刷板测试。A/B/C 都可以在 map_2 上验证零退化。

### 5.3 受影响的代码位置

| 函数 | 文件:行号 | 改动类型 |
|------|-----------|---------|
| `classic_try_path_bomb_unblock` | semantic_solver_port.cpp:9176 | A: 插入 feasible 检查 + save/restore |
| `eval_chain_for_box` (wall 收集) | semantic_solver_port.cpp:2680-2720 | B: 新增 bomb BFS + through-walls path 来源 |
| `eval_chain_for_box` (depth=2) | semantic_solver_port.cpp:2844-2860 | C: 改为 sequential + d2_max→5 |
| `eval_chain_for_box` (depth=3) | semantic_solver_port.cpp:2860 之后 | D: 新增 depth=3 sequential 块 |

总改动量: ~80-120 行 C++.

---

## 6. 零退化数学证明 (sketch)

**定义**: 路径质量 P(alg, map) = minimal total cost 或 是否 ABORT. 零退化 = P'(map) ≤ P(map) ∀map.

**对每项优化**:

- **A (path gate)**: 新行为: execute_bomb_task(w) iff feasible(S_after_blast).
  旧行为: execute_bomb_task(w) unconditionally.
  若旧行为找到解: 存在 w* s.t. 炸后 feasible 为 true (即使未检查) → 新行为也会执行 w* (feasible check 通过).
  若旧行为导致 ABORT (炸错墙): 新行为可能跳过 w* (feasible=false) → 尝试后续 wall → 结果 ≥ 旧行为.
  → **严格不退化**.

- **B (expand wall_cands)**: wall_cands' = wall_cands ∪ new_walls.
  若旧 chain 在 wall_cands 中找到解: 该解在 wall_cands' 中仍存在 → 新算法至少找到同样解.
  新 walls 可能提供更好的解 → 仅改进.
  → **不退化**.

- **C (seq depth=2)**: 若旧算法对 pair (w₁, w₂) 成功 (两边都在初始 state reachable):
  新算法中 w₁ 的 sequential evaluation 不改变 w₂ 的可达性 (因为 w₁ 已被炸, 条件更宽松) → 仍成功.
  → **包含旧算法的所有成功路径**.

- **D (depth=3)**: depth=3 只在 depth=1 和 depth=2 都失败后执行.
  若旧算法在 depth≤2 找到解 → depth=3 不触发.
  若旧算法在 depth≤2 失败 → 旧算法 ABORT; 新算法尝试 depth=3 → 可能找到解 (改进) 或继续 ABORT (不变).
  → **不退化**.

---

## 7. 边界情况分析

### 7.1 能否引入无限循环?

不能. 主循环每轮消耗 ≥1 个状态资源 (push box → box 到 target 后 deactivate; push bomb → bomb 消耗). Box/bomb 总数单调递减 → 主循环 ≤ box_count + bomb_count 次 → 必然终止.

### 7.2 能否导致 "overthink" (评估太多组合)?

depth=3 有截断策略 (wall_cands ≤ 8 + bomb ≥ 3). 若 wall_cands > 8 → 跳过 depth=3, 行为与旧算法一致.

### 7.3 能否产生次优路径?

chain_unblock 只负责 "炸墙解锁 stuck box", 不决定 box 推路径. Box 推路径由 Hungarian + 1-step LA 决定, 不受影响. 总代价可能因炸不同墙而变化, 但 feasible 检查保证了所有 box 仍可达.

### 7.4 与现有 `compute_essential_bombs` 的交互

`essential_bomb_mask` 机制防止一个 box 的 chain 消耗另一个 box 必须的 bomb. 扩展 wall_cands 后, 更多 wall 进入候选, 但 essential 机制继续过滤 → 不会误消耗.

---

## 8. 未覆盖的极端情况

以下情况即使实施全部 4 项优化仍无法处理:

1. **需要 >3 颗 bomb 的链**: depth=3 是上限. 若某地图需 4+ 颗 bomb 链式解锁, 仍会失败. 但比赛地图 ≤5 box, 4 bomb map_3 已触及上限, 更大的链极少见.

2. **bomb 自身的推路径也穿墙**: 若推 bomb 到 wall 的路径穿过多面墙, 需要 "炸前先炸其他墙来解锁 bomb 推路径". 当前方案不处理这种递归 — 但物理推箱子中, "推 bomb 穿多面墙" 极少见 (bomb 推路径通常较短).

3. **多 box 共享 critical wall**: 若 wall w 同时是 box A 和 box B 的关键墙, 炸 1 次应同时解两个 box. 当前 depth 评估针对单个 box (eval_chain_for_box), 不跨 box 优化. 但 Hungarian 的 feasible 检查 (A) 已覆盖跨 box 评估.

---

## 9. 总结

| 对比维度 | 当前算法 | 优化后 |
|---------|---------|-------|
| **wall 候选来源** | box BFS (5步) | + bomb BFS (3步) + box→target A\* path |
| **depth 上限** | 2 | 3 |
| **depth=2 评估方式** | simultaneous (初始 state) | sequential (post-blast state) |
| **path_unblock 保护** | 无 (贪心执行) | feasible gate |
| **map_2 (简单)** | ✓ | ✓ (零退化) |
| **map_3 (复杂)** | ✗ ABORT | ✓ 可解 |
| **计算量** | < 1ms | < 2ms (典型) / < 20ms (最差) |

---

## 10. 实施记录

### 2026-06-16: 立即修复 (修复方案 §C/§D 实现的 3 个缺陷)

**Fix 1: ChainSnap 补充 player 字段** (semantic_solver_port.cpp:2863-2910)

- 问题: sequential 评估的 `ChainSnap` 快照只保存 grid+bombs, 不保存 player.
  `seq_apply_blast_inplace` 炸墙后 player 不动 → 后续 `bomb_can_reach_wall`
  的 `solve_subtask_by_pos` 用原始 player 位置规划路径，虽然 grid 已修改
  (passage opened), 但 player 在远端时路径更长, 可能因步数上限/状态爆炸导致假阴性.
- 修复: `ChainSnap` 新增 `point p`, `seq_snapshot_save`/`restore` 同步存取;
  `seq_apply_blast_inplace` 炸后设 `player = bomb_pos` (推 bomb 后 player 站在 bomb 原位 — 合理近似).

**Fix 2: depth=3 添加 wall 排序** (semantic_solver_port.cpp:3055-3082)

- 问题: depth=2 有 wall 排序逻辑 (3017-3044 行, v3), 确保 chain[0] 物理可达.
  depth=3 缺失 → 若 sequential loop 输出的 w1 在 essential_mask 过滤后不可达,
  chain[0] 执行会失败.
- 修复: depth=3 排序: 从 3 面 wall 中找第一个 `bomb_can_reach_wall` 通过的作为 chain[0];
  若三面都不可达 → best_depth=0 (放弃 chain, 避免 execute 白跑).

**Fix 3: blast 语义一致性验证** (无代码变更)

- 确认 `BOMB_BLAST_RADIUS=0` → `collect_blast_tiles` 返回单 wall (Chebyshev ≤0).
  `seq_apply_blast_inplace` 和 `try_walls` 的 blast 语义一致 (均 1×1).
  无 mismatch, 无需修改.
